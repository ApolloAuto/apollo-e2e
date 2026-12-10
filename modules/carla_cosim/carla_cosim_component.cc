#include "carla_cosim_component.h"
#include "runtime_config.h"
#include "traffic_random.h"
#include "carla/sensor/data/CollisionEvent.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <set>
#include <limits>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <queue>
#include <tuple>
#include <utility>

#if defined(__SSSE3__)
#include <tmmintrin.h>
#endif

#include "carla/client/ActorList.h"
#include "carla/client/ActorSnapshot.h"
#include "carla/client/ActorAttribute.h"
#include "carla/client/BlueprintLibrary.h"
#include "carla/client/Waypoint.h"
#include "carla/rpc/AttachmentType.h"
#include "carla/rpc/Command.h"
#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "cyber/time/time.h"

namespace apollo {
namespace carla_cosim {
namespace {

using ::apollo::canbus::Chassis;
using ::apollo::control::ControlCommand;
using ::apollo::drivers::Image;
using ::apollo::drivers::PointCloud;
using ::apollo::localization::LocalizationEstimate;
using ::apollo::perception::PerceptionObstacle;
using ::apollo::perception::PerceptionObstacles;
using ::apollo::planning::ADCTrajectory;
using ::apollo::planning::PlanningCommand;
using ::apollo::transform::TransformStampeds;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kRadiansToDegrees = 180.0 / kPi;
constexpr double kSensorTickEpsilon = 1.0e-7;
using Steady = std::chrono::steady_clock;
Steady::duration Seconds(double seconds) {
    return std::chrono::duration_cast<Steady::duration>(std::chrono::duration<double>(seconds));
}
double WallTime() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
carla::rpc::VehicleControl HoldBrake() {
    carla::rpc::VehicleControl pedal;
    pedal.brake = 1;
    return pedal;
}
carla::rpc::VehicleControl ToPedals(const ControlCommand& command) {
    if (!std::isfinite(command.brake()) || !std::isfinite(command.throttle())
        || !std::isfinite(command.steering_target()))
        return HoldBrake();
    carla::rpc::VehicleControl pedal;
    pedal.brake = std::clamp(command.brake() / 100., 0., 1.);
    pedal.throttle = pedal.brake ? 0. : std::clamp(command.throttle() / 100., 0., 1.);
    pedal.steer = std::clamp(-command.steering_target() / 100., -1., 1.);
    pedal.hand_brake = command.parking_brake();
    pedal.reverse = command.gear_location() == Chassis::GEAR_REVERSE;
    return pedal;
}
#if defined(__SSSE3__)
void BgraToBgr(const carla::sensor::data::Color* source, uint8_t* destination, size_t width) {
    const auto mask = _mm_setr_epi8(0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, -1, -1, -1, -1);
    size_t x = 0;
    for (; x + 4 <= width; x += 4) {
        auto pixels = _mm_loadu_si128(reinterpret_cast<const __m128i*>(source + x));
        _mm_storeu_si128(reinterpret_cast<__m128i*>(destination + x * 3), _mm_shuffle_epi8(pixels, mask));
    }
    for (; x < width; ++x) {
        destination[x * 3] = source[x].b;
        destination[x * 3 + 1] = source[x].g;
        destination[x * 3 + 2] = source[x].r;
    }
}
#endif

double BicycleAngle(double a, double b) {
    if (std::abs(a) < 1e-6 || std::abs(b) < 1e-6)
        return .5 * (a + b);
    return kRadiansToDegrees
            * std::atan(2. / (1. / std::tan(a * kDegreesToRadians) + 1. / std::tan(b * kDegreesToRadians)));
}

std::array<double, 3> CarlaToEnu(double x, double y, double z) {
    return {x, -y, z};
}

std::array<double, 3> CarlaVectorToEnu(const carla::geom::Vector3D& vector) {
    return CarlaToEnu(vector.x, vector.y, vector.z);
}

std::array<double, 3> ScanToEnu(const std::array<float, 16>& m, const carla::geom::Vector3D& p) {
    auto axis = [&](int i) { return m[i] * double(p.x) + m[i + 1] * double(p.y) + m[i + 2] * double(p.z) + m[i + 3]; };
    return {axis(0), -axis(4), axis(8)};
}

double Distance2d(double x0, double y0, double x1, double y1) {
    const double dx = x0 - x1;
    const double dy = y0 - y1;
    return std::sqrt(dx * dx + dy * dy);
}

bool IsFinite(double value) {
    return std::isfinite(value);
}

void AddFootprint(
        PerceptionObstacle* obstacle,
        double x,
        double y,
        double z,
        double theta,
        double length,
        double width) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    for (const auto& corner : std::array<std::pair<double, double>, 4>{
                 std::make_pair(0.5, 0.5),
                 std::make_pair(-0.5, 0.5),
                 std::make_pair(-0.5, -0.5),
                 std::make_pair(0.5, -0.5)}) {
        const double dx = corner.first * length;
        const double dy = corner.second * width;
        auto* point = obstacle->add_polygon_point();
        point->set_x(x + c * dx - s * dy);
        point->set_y(y + s * dx + c * dy);
        point->set_z(z);
    }
}

std::string Lowercase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

}  // namespace

template <typename T>
void CarlaCosimComponent::FrameQueue<T>::Put(T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_)
        return;
    if (frames_.size() >= limit_) {
        frames_.pop_front();
    }
    frames_.push_back(std::move(value));
    ready_.notify_one();
}

template <typename T>
std::optional<T> CarlaCosimComponent::FrameQueue<T>::PopThrough(uint64_t frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (frames_.empty() || frames_.front().frame > frame)
        return std::nullopt;
    T value = std::move(frames_.front());
    frames_.pop_front();
    return value;
}

template <typename T>
void CarlaCosimComponent::FrameQueue<T>::Advance(uint64_t frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    through_ = frame;
    ready_.notify_one();
}

template <typename T>
std::optional<T> CarlaCosimComponent::FrameQueue<T>::WaitThrough() {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [&] { return closed_ || (!frames_.empty() && frames_.front().frame <= through_); });
    if (closed_)
        return std::nullopt;
    auto result = std::move(frames_.front());
    frames_.pop_front();
    return result;
}

template <typename T>
void CarlaCosimComponent::FrameQueue<T>::Close() {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    ready_.notify_all();
}

template <typename T>
std::optional<T> CarlaCosimComponent::FrameQueue<T>::Take(uint64_t frame, Steady::time_point deadline) {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait_until(lock, deadline, [&] {
        while (!frames_.empty() && frames_.front().frame < frame)
            frames_.pop_front();
        return closed_ || !frames_.empty();
    });
    if (closed_ || frames_.empty() || frames_.front().frame != frame)
        return std::nullopt;
    T entry = std::move(frames_.front());
    frames_.pop_front();
    return entry;
}

bool CarlaCosimComponent::Init() {
    try {
        if (InitializeBridge())
            return true;
    } catch (const std::exception& error) {
        AERROR << "CARLA bridge initialization failed: " << error.what();
    }
    Clear();
    return false;
}

bool CarlaCosimComponent::InitializeBridge() {
    if (!LoadConfig()) {
        return false;
    }
    if (!ConnectCarla()) {
        return false;
    }
    if (!ConfigureWorld()) {
        return false;
    }
    if (!SpawnActors()) {
        return false;
    }
    const bool surface = config_.publish_compass() || config_.publish_traversable_cloud();
    if ((config_.publish_raw_lidar() || (surface && !config_.compass_route_surface())) && !SpawnLidars()) {
        return false;
    }
    if ((config_.publish_cameras() || config_.publish_chase_camera()) && !SpawnCameras()) {
        return false;
    }
    const bool needs_route = config_.publish_compass() || (config_.publish_traversable_cloud() && config_.compass_route_surface());
    if (needs_route && config_.route_enabled() && !BuildRoute()) {
        if (config_.compass_route_surface())
            return false;
        AWARN << "No usable Compass mission, publishing sensor observations with zero distance";
    }
    if (config_.request_routing() && !SetRoutingGoal())
        return false;
    if (config_.collision_sensor()) {
        auto library = world_->GetBlueprintLibrary();
        const auto* bp = library->Find("sensor.other.collision");
        if (!bp)
            throw std::runtime_error("Missing collision blueprint");
        collision_ = std::static_pointer_cast<carla::client::Sensor>(world_->SpawnActor(*bp, {}, ego_.get()));
        owned_actors_.push_back(collision_);
        collision_->Listen([count = collisions_](auto data) {
            auto event = std::dynamic_pointer_cast<carla::sensor::data::CollisionEvent>(data);
            if (event) {
                ++*count;
                AWARN << "Collision at CARLA frame " << event->GetFrame();
            }
        });
    }
    if (config_.publish_traffic_lights() && !LoadTrafficLightMap()) {
        return false;
    }

    if (config_.publish_clock())
        clock_writer_ = node_->CreateWriter<cyber::proto::Clock>(config_.clock_channel());
    if (config_.publish_localization())
        localization_writer_ = node_->CreateWriter<LocalizationEstimate>(config_.localization_channel());
    if (config_.publish_chassis())
        chassis_writer_ = node_->CreateWriter<Chassis>(config_.chassis_channel());
    if (config_.publish_tf())
        tf_writer_ = node_->CreateWriter<TransformStampeds>(config_.tf_channel());
    if (config_.publish_raw_lidar()) {
        raw_lidar_writer_ = node_->CreateWriter<PointCloud>(config_.raw_lidar_channel());
    }
    if (config_.publish_traversable_cloud())
        traversable_writer_ = node_->CreateWriter<PointCloud>(config_.traversable_cloud_channel());
    if (config_.publish_compass()) {
        compass_writer_ = node_->CreateWriter<executor::CarlaPlanningFrame>(config_.compass_frame_channel());
    }
    if (config_.publish_truth() && !config_.truth_channel().empty()) {
        truth_writer_ = node_->CreateWriter<PerceptionObstacles>(config_.truth_channel());
    }
    if (config_.publish_perception()) {
        perception_writer_ = node_->CreateWriter<PerceptionObstacles>(config_.perception_channel());
    }
    if (config_.publish_traffic_lights()) {
        traffic_light_writer_ = node_->CreateWriter<perception::TrafficLightDetection>(config_.traffic_light_channel());
    }
    if (config_.relay_planning_command()) {
        routing_writer_ = node_->CreateWriter<routing::RoutingResponse>(config_.routing_response_channel());
    }
    if (RouteEndConfigured()) {
        lane_follow_client_ = node_->CreateClient<external_command::LaneFollowCommand, external_command::CommandStatus>(
                config_.lane_follow_service());
    }

    for (const auto& camera : cameras_) {
        camera_writers_[camera.config.channel()] = node_->CreateWriter<Image>(camera.config.channel());
    }

    if (chase_)
        camera_writers_[chase_->config.channel()] = node_->CreateWriter<Image>(chase_->config.channel());
    if (config_.dreamview_hd())
        camera_writers_[config_.preview_channel()] = node_->CreateWriter<Image>(config_.preview_channel());
    if (config_.subscribe_control())
        control_reader_ = node_->CreateReader<ControlCommand>(config_.control_channel(),
                [this](const std::shared_ptr<ControlCommand>& message) { OnControl(message); });
    if (config_.subscribe_planning()) {
        planning_reader_ = node_->CreateReader<ADCTrajectory>(
                Lockstep() ? config_.standard_planning_channel() : config_.planning_channel(),
                [this](const std::shared_ptr<ADCTrajectory>& message) { OnPlanning(message); });
    }
    if (config_.relay_planning_command() || lane_follow_client_) {
        planning_command_reader_ = node_->CreateReader<PlanningCommand>(
                config_.planning_command_channel(),
                [this](const std::shared_ptr<PlanningCommand>& message) { OnPlanningCommand(message); });
    }

    if ((config_.publish_clock() && !clock_writer_)
        || (config_.publish_localization() && !localization_writer_)
        || (config_.publish_chassis() && !chassis_writer_)
        || (config_.publish_tf() && !tf_writer_)
        || (config_.subscribe_control() && !control_reader_)
        || (config_.subscribe_planning() && !planning_reader_)
        || (config_.publish_compass() && !compass_writer_)
        || (config_.publish_traversable_cloud() && !traversable_writer_)
        || (RouteEndConfigured() && (!lane_follow_client_ || !planning_command_reader_))
        || (config_.relay_planning_command() && (!planning_command_reader_ || !routing_writer_))
        || (config_.publish_raw_lidar() && (!raw_lidar_writer_))
        || (config_.publish_truth() && !config_.truth_channel().empty() && !truth_writer_)
        || (config_.publish_perception() && !perception_writer_)
        || (config_.publish_traffic_lights() && !traffic_light_writer_)
        || std::any_of(
                camera_writers_.begin(), camera_writers_.end(), [](const auto& entry) { return !entry.second; })) {
        AERROR << "Failed to create CARLA co-simulation Cyber endpoints";
        return false;
    }

    stop_.store(false);
    camera_stop_.store(false);
    next_pedal_ = HoldBrake();
    if (raw_lidar_sensor_)
        raw_worker_ = std::thread(&CarlaCosimComponent::LidarLoop, this, false);
    if (semantic_lidar_sensor_)
        semantic_worker_ = std::thread(&CarlaCosimComponent::LidarLoop, this, true);
    if (chase_)
        chase_worker_ = std::thread(&CarlaCosimComponent::ChaseLoop, this);
    if (Lockstep() && config_.driver() == CarlaCosimConfig::AUTOPILOT && config_.publish_cameras() && truth_writer_
        && !config_.has_truth_period_s())
        truth_worker_ = std::thread(&CarlaCosimComponent::TruthLoop, this);
    if (config_.publish_cameras() && (!Lockstep() || config_.driver() == CarlaCosimConfig::AUTOPILOT)) {
        camera_worker_ = std::thread(&CarlaCosimComponent::CameraPublisherLoop, this);
    }
    worker_ = std::thread(&CarlaCosimComponent::Run, this);
    AINFO << "CARLA C++ co-simulation component started at " << config_.host() << ":" << config_.port();
    return true;
}

bool CarlaCosimComponent::LoadConfig() {
    if (!GetProtoConfig(&config_))
        return false;
    LoadProfileFiles(ConfigFilePath(), &config_);
    if (const char* host = std::getenv("CARLA_HOST"))
        config_.set_host(host);
    current_timestamp_ = config_.time_base_s();
    auto port_from_env = [](const char* name, uint32_t fallback) -> uint32_t {
        const char* value = std::getenv(name);
        if (!value)
            return fallback;
        size_t end = 0;
        auto port = std::stoul(value, &end);
        if (value[end] || !port || port > 65535)
            throw std::invalid_argument(name);
        return port;
    };
    config_.set_port(port_from_env("CARLA_PORT", config_.port()));
    config_.set_traffic_manager_port(port_from_env("CARLA_TM_PORT", config_.traffic_manager_port()));
    ResolveConfig(&config_);
    AINFO << "Loaded " << ConfigFilePath() << " mode=" << config_.mode()
          << " execution=" << CarlaCosimConfig::Execution_Name(config_.execution()) << " CARLA=" << config_.host()
          << ':' << config_.port();
    return true;
}

bool CarlaCosimComponent::ConnectCarla() {
    try {
        client_ = std::make_unique<carla::client::Client>(config_.host(), static_cast<uint16_t>(config_.port()));
        client_->SetTimeout(carla::time_duration(std::chrono::duration<double>(config_.timeout_s())));
        client_->GetServerVersion();
        world_ = client_->GetWorld();
    } catch (const std::exception& error) {
        AERROR << "Cannot connect to CARLA: " << error.what();
        return false;
    }
    return true;
}

bool CarlaCosimComponent::ConfigureWorld() {
    if (!world_.has_value()) {
        return false;
    }
    try {
        const std::string current
                = world_->GetMap()->GetName().substr(world_->GetMap()->GetName().find_last_of('/') + 1);
        if (current != config_.town()) {
            *world_ = client_->LoadWorld(config_.town());
        }
        original_settings_ = world_->GetSettings();
        original_weather_ = world_->GetWeather();
        auto settings = *original_settings_;
        settings.synchronous_mode = true;
        settings.no_rendering_mode = config_.no_rendering_mode();
        settings.fixed_delta_seconds = config_.fixed_delta_s();
        settings.substepping = true;
        settings.max_substep_delta_time = config_.substep_delta_s();
        settings.max_substeps = static_cast<int>(config_.max_substeps());
        world_->ApplySettings(settings, client_->GetTimeout());
        if (config_.apply_weather() && !config_.weather().empty()) {
            const auto weather = config_.weather();
            if (weather == "ClearNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::ClearNoon);
            } else if (weather == "CloudyNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::CloudyNoon);
            } else if (weather == "WetNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::WetNoon);
            } else if (weather == "WetCloudyNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::WetCloudyNoon);
            } else if (weather == "MidRainyNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::MidRainyNoon);
            } else if (weather == "HardRainNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::HardRainNoon);
            } else if (weather == "SoftRainNoon") {
                world_->SetWeather(carla::rpc::WeatherParameters::SoftRainNoon);
            } else if (weather == "ClearSunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::ClearSunset);
            } else if (weather == "CloudySunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::CloudySunset);
            } else if (weather == "WetSunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::WetSunset);
            } else if (weather == "WetCloudySunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::WetCloudySunset);
            } else if (weather == "MidRainSunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::MidRainSunset);
            } else if (weather == "HardRainSunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::HardRainSunset);
            } else if (weather == "SoftRainSunset") {
                world_->SetWeather(carla::rpc::WeatherParameters::SoftRainSunset);
            } else if (weather == "ClearNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::ClearNight);
            } else if (weather == "CloudyNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::CloudyNight);
            } else if (weather == "WetNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::WetNight);
            } else if (weather == "WetCloudyNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::WetCloudyNight);
            } else if (weather == "SoftRainNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::SoftRainNight);
            } else if (weather == "MidRainyNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::MidRainyNight);
            } else if (weather == "HardRainNight") {
                world_->SetWeather(carla::rpc::WeatherParameters::HardRainNight);
            } else if (weather == "DustStorm") {
                world_->SetWeather(carla::rpc::WeatherParameters::DustStorm);
            } else if (weather == "Default") {
                world_->SetWeather(carla::rpc::WeatherParameters::Default);
            } else {
                AERROR << "Unknown CARLA weather preset " << weather;
                return false;
            }
        }

    } catch (const std::exception& error) {
        AERROR << "Cannot configure CARLA world: " << error.what();
        return false;
    }
    return true;
}

bool CarlaCosimComponent::SpawnActors() {
    if (!world_.has_value()) {
        return false;
    }
    try {
        auto actors = world_->GetActors();
        std::vector<carla::rpc::Command> destroy;
        for (const auto& actor : *actors) {
            const auto type = actor->GetTypeId();
            if (type.rfind("sensor.", 0) == 0 || type.rfind("vehicle.", 0) == 0 || type.rfind("walker.", 0) == 0
                || type.rfind("controller.", 0) == 0) {
                if (type == "controller.ai.walker")
                    std::static_pointer_cast<carla::client::WalkerAIController>(actor)->Stop();
                destroy.emplace_back(carla::rpc::Command::DestroyActor(actor->GetId()));
            }
        }
        if (!destroy.empty())
            client_->ApplyBatchSync(std::move(destroy), false);
        world_->Tick(client_->GetTimeout());

        auto library = world_->GetBlueprintLibrary();
        const auto* ego_blueprint = library->Find(config_.ego_blueprint());
        if (ego_blueprint == nullptr) {
            AERROR << "Missing CARLA ego blueprint " << config_.ego_blueprint();
            return false;
        }
        auto ego_description = *ego_blueprint;
        if (ego_description.ContainsAttribute("role_name")) {
            ego_description.SetAttribute("role_name", config_.ego_role_name());
        }
        if (ego_description.ContainsAttribute("sticky_control")) {
            ego_description.SetAttribute("sticky_control", config_.sticky_control() ? "true" : "false");
        }
        carla::geom::Transform spawn;
        const auto points = world_->GetMap()->GetRecommendedSpawnPoints();
        if (config_.use_explicit_spawn()) {
            spawn.location
                    = {static_cast<float>(config_.spawn_x()),
                       static_cast<float>(config_.spawn_y()),
                       static_cast<float>(config_.spawn_z())};
            spawn.rotation.yaw = static_cast<float>(config_.spawn_yaw());
        } else if (!points.empty()) {
            const int n = static_cast<int>(points.size());
            spawn = points[(config_.spawn_index() % n + n) % n];
        } else {
            AERROR << "CARLA map has no spawn points";
            return false;
        }
        ego_ = std::static_pointer_cast<carla::client::Vehicle>(world_->TrySpawnActor(ego_description, spawn));
        if (!ego_) {
            AERROR << "Cannot spawn CARLA ego at configured spawn (occupied?)";
            return false;
        }
        owned_actors_.push_back(ego_);
        world_->Tick(client_->GetTimeout());
        auto physics = ego_->GetPhysicsControl();
        for (auto& wheel : physics.wheels) {
            if (wheel.affected_by_steering)
                wheel.max_steer_angle = config_.max_wheel_steer_deg();
        }
        physics.steering_curve = {{0.f, 1.f}, {500.f, 1.f}};
        ego_->ApplyPhysicsControl(physics);
        const auto settle_ticks = static_cast<uint32_t>(
                std::max(0.0, std::round(config_.ego_settle_brake_s() / config_.fixed_delta_s())));
        for (uint32_t i = 0; i < settle_ticks; ++i) {
            ego_->ApplyControl(carla::rpc::VehicleControl(0.0f, 0.0f, 1.0f, false, false, false, 0));
            world_->Tick(client_->GetTimeout());
        }
        if (!MeasureVehicleGeometry() || (config_.measure_max_steer() && !MeasureMaxSteer())) {
            return false;
        }
        // Keep traffic creation bounded and deterministic. The traffic manager
        // owns the actual per-tick vehicle control.
        if (config_.traffic_vehicles() > 0) {
            auto tm = client_->GetInstanceTM(static_cast<uint16_t>(config_.traffic_manager_port()));
            tm.SetSynchronousMode(true);
            tm_sync_ = true;
            tm.SetRandomDeviceSeed(config_.seed());
            auto vehicle_blueprints = library->Filter("vehicle.*");
            std::vector<const carla::client::ActorBlueprint*> candidates;
            for (const auto& blueprint : *vehicle_blueprints) {
                if (blueprint.ContainsAttribute("number_of_wheels")
                    && blueprint.GetAttribute("number_of_wheels").As<int>() == 4) {
                    candidates.push_back(&blueprint);
                }
            }
            std::sort(candidates.begin(), candidates.end(), [](const auto* first, const auto* second) {
                return first->GetId() < second->GetId();
            });
            TrafficRandom rng(config_.seed());
            auto shuffled_points = points;
            const auto ego_location = ego_->GetLocation();
            shuffled_points.erase(
                    std::remove_if(
                            shuffled_points.begin(),
                            shuffled_points.end(),
                            [&](const carla::geom::Transform& point) {
                                return point.location.Distance(ego_location) <= config_.traffic_ego_clearance_m();
                            }),
                    shuffled_points.end());
            rng.Shuffle(&shuffled_points);
            std::vector<carla::rpc::Command> commands;
            const size_t count = std::min<size_t>(config_.traffic_vehicles(), shuffled_points.size());
            for (size_t i = 0; i < count && !candidates.empty(); ++i) {
                const auto& blueprint = *candidates[rng.Index(candidates.size())];
                auto description = blueprint.MakeActorDescription();
                for (auto& attribute : description.attributes) {
                    if (attribute.id == "role_name") {
                        attribute.value = "autopilot";
                    }
                }
                carla::rpc::Command::SpawnActor spawn(description, shuffled_points[i]);
                spawn.do_after.emplace_back(carla::rpc::Command::SetAutopilot(0, true, config_.traffic_manager_port()));
                commands.emplace_back(std::move(spawn));
            }
            std::vector<carla::SharedPtr<carla::client::Actor>> traffic;
            for (const auto& response : client_->ApplyBatchSync(std::move(commands), true)) {
                if (!response.HasError()) {
                    auto actor = world_->GetActor(response.Get());
                    if (actor) {
                        owned_actors_.push_back(actor);
                        traffic.push_back(actor);
                    }
                }
            }
            if (!traffic.empty())
                tm.RegisterVehicles(traffic);
        }
        SpawnWalkers();
        if (config_.driver() == CarlaCosimConfig::AUTOPILOT) {
            auto tm = client_->GetInstanceTM(static_cast<uint16_t>(config_.traffic_manager_port()));
            tm.SetSynchronousMode(true);
            tm_sync_ = true;
            if (!config_.traffic_vehicles())
                tm.SetRandomDeviceSeed(config_.seed());
            ego_->SetAutopilot(true, config_.traffic_manager_port());
            tm.SetPercentageSpeedDifference(ego_, static_cast<float>(config_.autopilot_speed_diff_pct()));
            tm.SetAutoLaneChange(ego_, false);
            tm.SetPercentageRunningLight(ego_, 0.0f);
        } else {
            ego_->ApplyControl(carla::rpc::VehicleControl(0.0f, 0.0f, 1.0f, false, false, false, 0));
        }

    } catch (const std::exception& error) {
        AERROR << "Cannot spawn CARLA actors: " << error.what();
        return false;
    }
    return true;
}

bool CarlaCosimComponent::MeasureVehicleGeometry() {
    if (!ego_) {
        return false;
    }
    if (!config_.measure_geometry()) {
        geometry_.rear_axle_x = config_.rear_axle_x_m();
        geometry_.wheel_base = config_.wheel_base_m();
        geometry_.front_axle_x = geometry_.rear_axle_x + geometry_.wheel_base;
        const auto box = ego_->GetBoundingBox();
        geometry_.length = 2.0 * box.extent.x;
        geometry_.width = 2.0 * box.extent.y;
        geometry_.height = 2.0 * box.extent.z;
        geometry_.bbox_center_x = box.location.x;
        return true;
    }
    const auto physics = ego_->GetPhysicsControl();
    const auto actor_transform = ego_->GetTransform();
    std::vector<double> front;
    std::vector<double> rear;
    std::vector<double> lateral;
    for (const auto& wheel : physics.wheels) {
        auto position = wheel.location;
        actor_transform.InverseTransformPoint(position);
        (wheel.affected_by_steering ? front : rear).push_back(position.x);
        lateral.push_back(position.y);
        if (&wheel == &physics.wheels.front())
            geometry_.wheel_radius = wheel.wheel_radius / 100.;
    }
    if (front.empty() || rear.empty() || lateral.size() < 2) {
        AERROR << "CARLA vehicle has no measurable front/rear axle geometry";
        return false;
    }
    geometry_.front_axle_x = std::accumulate(front.begin(), front.end(), 0.0) / front.size();
    geometry_.rear_axle_x = std::accumulate(rear.begin(), rear.end(), 0.0) / rear.size();
    geometry_.wheel_base = geometry_.front_axle_x - geometry_.rear_axle_x;
    geometry_.track_width
            = *std::max_element(lateral.begin(), lateral.end()) - *std::min_element(lateral.begin(), lateral.end());
    const auto box = ego_->GetBoundingBox();
    geometry_.length = 2.0 * box.extent.x;
    geometry_.width = 2.0 * box.extent.y;
    geometry_.height = 2.0 * box.extent.z;
    geometry_.bbox_center_x = box.location.x;
    if (!(geometry_.wheel_base > 0.0)) {
        AERROR << "CARLA vehicle wheelbase is not positive";
        return false;
    }
    config_.set_rear_axle_x_m(geometry_.rear_axle_x);
    config_.set_wheel_base_m(geometry_.wheel_base);
    AINFO << "Measured ego geometry rear_axle_x=" << geometry_.rear_axle_x << " wheel_base=" << geometry_.wheel_base
          << " track_width=" << geometry_.track_width;
    return true;
}

bool CarlaCosimComponent::MeasureMaxSteer() {
    if (!ego_) {
        return false;
    }
    const auto ticks = std::max<uint32_t>(1, config_.geometry_settle_ticks());
    for (uint32_t i = 0; i < ticks; ++i) {
        ego_->ApplyControl(carla::rpc::VehicleControl(0.0f, 1.0f, 1.0f, false, false, false, 0));
        world_->Tick(client_->GetTimeout());
    }
    const double front_left = ego_->GetWheelSteerAngle(carla::client::Vehicle::WheelLocation::FL_Wheel);
    const double front_right = ego_->GetWheelSteerAngle(carla::client::Vehicle::WheelLocation::FR_Wheel);
    for (uint32_t i = 0; i < ticks; ++i) {
        ego_->ApplyControl(carla::rpc::VehicleControl(0.0f, 0.0f, 1.0f, false, false, false, 0));
        world_->Tick(client_->GetTimeout());
    }
    if (std::max(std::abs(front_left), std::abs(front_right)) < 1.0) {
        AERROR << "CARLA front wheels did not steer during geometry measurement";
        return false;
    }
    const double inner = std::max(front_left, front_right);
    const double outer = std::min(front_left, front_right);
    measured_max_steer_deg_ = BicycleAngle(inner, outer);
    if (!(measured_max_steer_deg_ > 0.0 && IsFinite(measured_max_steer_deg_))) {
        AERROR << "CARLA measured invalid maximum steering angle";
        return false;
    }
    std::ifstream profile(config_.vehicle_param_file());
    const std::string text((std::istreambuf_iterator<char>(profile)), {});
    std::smatch maximum, ratio;
    if (std::regex_search(text, maximum, std::regex(R"(\bmax_steer_angle\s*:\s*([-+.eE\d]+))"))
        && std::regex_search(text, ratio, std::regex(R"(\bsteer_ratio\s*:\s*([-+.eE\d]+))"))) {
        const double profile_ratio = std::stod(ratio[1]);
        const double limit = std::stod(maximum[1]) * kRadiansToDegrees / profile_ratio;
        if (std::abs(limit - measured_max_steer_deg_) > .02 * measured_max_steer_deg_
            || std::abs(profile_ratio - config_.steer_ratio()) > 1e-6)
            AWARN << "Apollo vehicle profile steering limit=" << limit << " deg, ratio=" << profile_ratio
                  << "; CARLA measured limit=" << measured_max_steer_deg_
                  << " deg, configured ratio=" << config_.steer_ratio();
    } else {
        AWARN << "Cannot check steering in " << config_.vehicle_param_file();
    }
    AINFO << "Measured ego maximum bicycle steering angle " << measured_max_steer_deg_ << " degrees";
    return true;
}

void CarlaCosimComponent::SpawnWalkers() {
    if (!config_.traffic_walkers())
        return;
    world_->SetPedestriansSeed(config_.seed());
    auto library = world_->GetBlueprintLibrary();
    auto walkers = library->Filter("walker.pedestrian.*");
    auto controller = library->Find("controller.ai.walker");
    if (walkers->empty() || !controller)
        return;
    std::vector<const carla::client::ActorBlueprint*> candidates;
    for (const auto& blueprint : *walkers) {
        candidates.push_back(&blueprint);
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto* first, const auto* second) {
        return first->GetId() < second->GetId();
    });
    if (candidates.empty()) {
        return;
    }
    const auto centre = ego_->GetLocation();
    TrafficRandom rng(config_.seed());
    auto nearby = [&](uint64_t& tries) -> std::optional<carla::geom::Location> {
        while (tries > 0) {
            --tries;
            auto point = world_->GetRandomLocationFromNavigation();
            if (point && point->Distance(centre) <= config_.walker_radius_m()) {
                return point;
            }
        }
        return std::nullopt;
    };
    std::vector<carla::geom::Location> starts;
    starts.reserve(config_.traffic_walkers());
    uint64_t tries = uint64_t(config_.walker_nav_tries()) * config_.traffic_walkers();
    for (uint32_t i = 0; i < config_.traffic_walkers(); ++i) {
        auto start = nearby(tries);
        if (!start) {
            break;
        }
        start->z += config_.walker_spawn_raise_m();
        starts.push_back(*start);
    }
    if (starts.empty()) {
        return;
    }
    std::vector<float> speeds;
    std::vector<carla::rpc::Command> walker_commands;
    speeds.reserve(starts.size());
    for (const auto& start : starts) {
        const auto* blueprint = candidates[rng.Index(candidates.size())];
        auto description = blueprint->MakeActorDescription();
        for (auto& attribute : description.attributes) {
            if (attribute.id == "is_invincible") {
                attribute.value = "false";
            }
        }
        float speed = config_.walker_default_speed_mps();
        if (blueprint->ContainsAttribute("speed")) {
            const auto& speed_attribute = blueprint->GetAttribute("speed");
            if (speed_attribute.GetRecommendedValues().size() > 1) {
                try {
                    speed = std::stof(speed_attribute.GetRecommendedValues()[1]);
                } catch (...) {
                    speed = config_.walker_default_speed_mps();
                }
            }
        }
        speeds.push_back(speed);
        walker_commands.emplace_back(carla::rpc::Command::SpawnActor(description, carla::geom::Transform(start)));
    }
    const auto walker_results = client_->ApplyBatchSync(std::move(walker_commands), true);
    std::vector<std::pair<carla::rpc::ActorId, float>> spawned;
    for (size_t i = 0; i < walker_results.size() && i < speeds.size(); ++i) {
        if (walker_results[i].HasError()) {
            continue;
        }
        auto walker = world_->GetActor(walker_results[i].Get());
        if (walker) {
            owned_actors_.push_back(walker);
            spawned.emplace_back(walker_results[i].Get(), speeds[i]);
        }
    }
    std::vector<carla::rpc::Command> controller_commands;
    for (const auto& [walker_id, speed] : spawned) {
        (void)speed;
        controller_commands.emplace_back(carla::rpc::Command::SpawnActor(
                controller->MakeActorDescription(), carla::geom::Transform(), walker_id));
    }
    const auto controller_results = client_->ApplyBatchSync(std::move(controller_commands), true);
    world_->SetPedestriansCrossFactor(config_.walker_cross_factor());
    for (size_t i = 0; i < controller_results.size() && i < spawned.size(); ++i) {
        if (controller_results[i].HasError()) {
            continue;
        }
        auto ai = std::static_pointer_cast<carla::client::WalkerAIController>(
                world_->GetActor(controller_results[i].Get()));
        if (!ai) {
            continue;
        }
        owned_actors_.push_back(ai);
        walker_controllers_.push_back(ai);
        ai->Start();
        tries = config_.walker_nav_tries();
        auto goal = nearby(tries);
        if (!goal) {
            goal = world_->GetRandomLocationFromNavigation();
        }
        if (goal) {
            ai->GoToLocation(*goal);
        }
        ai->SetMaxSpeed(spawned[i].second);
    }
    world_->Tick(client_->GetTimeout());
}

bool CarlaCosimComponent::SpawnCameras() {
    if (!world_.has_value() || !ego_) {
        return false;
    }
    auto library = world_->GetBlueprintLibrary();
    camera_period_ticks_ = std::max<uint64_t>(
            1, static_cast<uint64_t>(std::llround(config_.camera_period_s() / config_.fixed_delta_s())));
    camera_phase_ = 0;
    if (config_.publish_cameras())
        for (const auto& camera_config : config_.cameras()) {
            const auto* blueprint = library->Find("sensor.camera.rgb");
            if (blueprint == nullptr) {
                return false;
            }
            auto camera_blueprint = *blueprint;
            const unsigned scale = config_.dreamview_hd() && camera_config.name() == config_.preview_camera() ? 2 : 1;
            camera_blueprint.SetAttribute("image_size_x", std::to_string(scale * camera_config.render_width()));
            camera_blueprint.SetAttribute("image_size_y", std::to_string(scale * camera_config.render_height()));
            camera_blueprint.SetAttribute("fov", std::to_string(camera_config.fov_deg()));
            std::ostringstream period;
            period << std::fixed << std::setprecision(9) << (camera_config.sensor_tick_s() - kSensorTickEpsilon);
            camera_blueprint.SetAttribute("sensor_tick", period.str());
            camera_blueprint.SetAttribute("role_name", camera_config.name());
            if ((!camera_config.post_process_profile().empty()
                 && !camera_blueprint.ContainsAttribute("post_process_profile"))
                || ((camera_config.has_camera_srgb() ? camera_config.camera_srgb() : config_.camera_srgb())
                    && !camera_blueprint.ContainsAttribute("enable_postprocess_effects")))
                throw std::runtime_error("CARLA RGB blueprint lacks requested postprocessing");
            if (camera_blueprint.ContainsAttribute("post_process_profile")
                && !camera_config.post_process_profile().empty()) {
                camera_blueprint.SetAttribute("post_process_profile", camera_config.post_process_profile());
            }
            if (camera_blueprint.ContainsAttribute("enable_postprocess_effects")) {
                camera_blueprint.SetAttribute(
                        "enable_postprocess_effects", camera_config.enable_postprocess_effects() ? "True" : "False");
            }

            carla::geom::Transform transform;
            transform.location
                    = {static_cast<float>(config_.rear_axle_x_m() + camera_config.position_x()),
                       static_cast<float>(-camera_config.position_y()),
                       static_cast<float>(config_.rig_origin_height_m() + camera_config.position_z())};
            transform.rotation.pitch = static_cast<float>(-camera_config.pitch() * kRadiansToDegrees);
            transform.rotation.yaw = static_cast<float>(-camera_config.yaw() * kRadiansToDegrees);
            transform.rotation.roll = static_cast<float>(camera_config.roll() * kRadiansToDegrees);
            auto sensor = std::static_pointer_cast<carla::client::Sensor>(
                    world_->SpawnActor(camera_blueprint, transform, ego_.get()));
            if (!sensor) {
                AERROR << "Cannot spawn camera " << camera_config.name();
                return false;
            }
            auto queue = std::make_shared<FrameQueue<ImageFrame>>(config_.camera_queue_size());
            owned_actors_.push_back(sensor);
            cameras_.push_back(CameraRuntime{camera_config, sensor, queue});
            sensor->Listen([queue](auto data) { OnCamera(queue, data); });
        }
    if (!cameras_.empty()) {
        image_pool_ = std::make_unique<cyber::base::ThreadPool>(cameras_.size(), cameras_.size() + 1);
        FindCameraPhase();
    }
    if (config_.publish_chase_camera()) {
        const auto* blueprint = library->Find("sensor.camera.rgb");
        if (blueprint == nullptr) {
            return false;
        }
        auto chase_blueprint = *blueprint;
        const CameraConfig chase_config = config_.chase_camera();
        chase_blueprint.SetAttribute("role_name", chase_config.name());
        chase_blueprint.SetAttribute("image_size_x", std::to_string(chase_config.render_width()));
        chase_blueprint.SetAttribute("image_size_y", std::to_string(chase_config.render_height()));
        chase_blueprint.SetAttribute("fov", std::to_string(chase_config.fov_deg()));
        std::ostringstream chase_period;
        chase_period << std::fixed << std::setprecision(9) << (chase_config.sensor_tick_s());
        chase_blueprint.SetAttribute("sensor_tick", chase_period.str());
        if (chase_blueprint.ContainsAttribute("post_process_profile") && !chase_config.post_process_profile().empty()) {
            chase_blueprint.SetAttribute("post_process_profile", chase_config.post_process_profile());
        }
        if (chase_config.has_enable_postprocess_effects()
            && chase_blueprint.ContainsAttribute("enable_postprocess_effects")) {
            chase_blueprint.SetAttribute(
                    "enable_postprocess_effects", chase_config.enable_postprocess_effects() ? "True" : "False");
        }
        carla::geom::Transform transform;
        transform.location
                = {static_cast<float>(chase_config.position_x()),
                   static_cast<float>(-chase_config.position_y()),
                   static_cast<float>(chase_config.position_z())};
        transform.rotation.pitch = static_cast<float>(-chase_config.pitch() * kRadiansToDegrees);
        transform.rotation.yaw = static_cast<float>(-chase_config.yaw() * kRadiansToDegrees);
        transform.rotation.roll = static_cast<float>(chase_config.roll() * kRadiansToDegrees);
        const auto chase = std::static_pointer_cast<carla::client::Sensor>(
                world_->SpawnActor(chase_blueprint, transform, ego_.get()));
        if (!chase) {
            return false;
        }
        auto queue = std::make_shared<FrameQueue<ImageFrame>>(1);
        chase_ = CameraRuntime{chase_config, chase, queue};
        owned_actors_.push_back(chase);
        chase->Listen([queue](auto data) { OnCamera(queue, data); });
    }
    return true;
}

bool CarlaCosimComponent::SpawnLidars() {
    if (!world_.has_value() || !ego_) {
        return false;
    }
    auto library = world_->GetBlueprintLibrary();
    if (config_.publish_raw_lidar()) {
        const auto* blueprint = library->Find("sensor.lidar.ray_cast");
        if (blueprint == nullptr) {
            return false;
        }
        auto lidar_blueprint = *blueprint;
        const auto& lidar = config_.raw_lidar();
        lidar_blueprint.SetAttribute("role_name", lidar.role_name());
        lidar_blueprint.SetAttribute("channels", std::to_string(lidar.channels()));
        lidar_blueprint.SetAttribute("range", std::to_string(lidar.range_m()));
        lidar_blueprint.SetAttribute("upper_fov", std::to_string(lidar.upper_fov_deg()));
        lidar_blueprint.SetAttribute("lower_fov", std::to_string(lidar.lower_fov_deg()));
        lidar_blueprint.SetAttribute("horizontal_fov", std::to_string(lidar.horizontal_fov_deg()));
        lidar_blueprint.SetAttribute("rotation_frequency", std::to_string(lidar.rotation_frequency_hz()));
        lidar_blueprint.SetAttribute("points_per_second", std::to_string(lidar.points_per_second()));
        std::ostringstream lidar_period;
        lidar_period << std::fixed << std::setprecision(9) << (lidar.sensor_tick_s() - kSensorTickEpsilon);
        lidar_blueprint.SetAttribute("sensor_tick", lidar_period.str());
        carla::geom::Transform transform;
        const auto& box = ego_->GetBoundingBox();
        const float mount_x = static_cast<float>(
                box.location.x + (lidar.mount_x_from_bbox_front() ? box.extent.x : 0.0) + lidar.mount_x_m());
        const float mount_y = static_cast<float>(lidar.mount_y_m());
        const float mount_z = static_cast<float>(
                box.location.z + (lidar.mount_z_from_bbox_top() ? box.extent.z : 0.0) + lidar.mount_z_m()
                + (lidar.has_mount_z_extent_fraction() ? lidar.mount_z_extent_fraction() * box.extent.z : 0.0));
        raw_mount_ = {mount_x, mount_y, mount_z};
        transform.location = raw_mount_;
        transform.rotation.roll = static_cast<float>(lidar.mount_roll_deg());
        transform.rotation.pitch = static_cast<float>(lidar.mount_pitch_deg());
        transform.rotation.yaw = static_cast<float>(lidar.mount_yaw_deg());
        raw_lidar_sensor_ = std::static_pointer_cast<carla::client::Sensor>(
                world_->SpawnActor(lidar_blueprint, transform, ego_.get()));
        if (!raw_lidar_sensor_) {
            return false;
        }
        raw_lidar_queue_ = std::make_shared<FrameQueue<LidarFrame>>(config_.lidar_queue_size());
        owned_actors_.push_back(raw_lidar_sensor_);
        raw_lidar_sensor_->Listen([queue = raw_lidar_queue_](auto data) { OnRawLidar(queue, data); });
    }
    if ((config_.publish_compass() || config_.publish_traversable_cloud()) && !config_.compass_route_surface()) {
        const auto* blueprint = library->Find("sensor.lidar.ray_cast_semantic");
        if (blueprint == nullptr) {
            return false;
        }
        auto lidar_blueprint = *blueprint;
        const auto& lidar = config_.compass_lidar();
        lidar_blueprint.SetAttribute("role_name", lidar.role_name());
        lidar_blueprint.SetAttribute("channels", std::to_string(lidar.channels()));
        lidar_blueprint.SetAttribute("range", std::to_string(lidar.range_m()));
        lidar_blueprint.SetAttribute("upper_fov", std::to_string(lidar.upper_fov_deg()));
        lidar_blueprint.SetAttribute("lower_fov", std::to_string(lidar.lower_fov_deg()));
        lidar_blueprint.SetAttribute("horizontal_fov", std::to_string(lidar.horizontal_fov_deg()));
        lidar_blueprint.SetAttribute("rotation_frequency", std::to_string(lidar.rotation_frequency_hz()));
        lidar_blueprint.SetAttribute("points_per_second", std::to_string(lidar.points_per_second()));
        std::ostringstream compass_period;
        compass_period << std::fixed << std::setprecision(9) << (lidar.sensor_tick_s() - kSensorTickEpsilon);
        lidar_blueprint.SetAttribute("sensor_tick", compass_period.str());
        carla::geom::Transform transform;
        const auto& box = ego_->GetBoundingBox();
        transform.location
                = {static_cast<float>(
                           box.location.x + (lidar.mount_x_from_bbox_front() ? box.extent.x : 0.0) + lidar.mount_x_m()),
                   static_cast<float>(lidar.mount_y_m()),
                   static_cast<float>(
                           box.location.z + (lidar.mount_z_from_bbox_top() ? box.extent.z : 0.0) + lidar.mount_z_m()
                           + (lidar.has_mount_z_extent_fraction() ? lidar.mount_z_extent_fraction() * box.extent.z
                                                                  : 0.0))};
        transform.rotation.roll = static_cast<float>(lidar.mount_roll_deg());
        transform.rotation.pitch = static_cast<float>(lidar.mount_pitch_deg());
        transform.rotation.yaw = static_cast<float>(lidar.mount_yaw_deg());
        semantic_lidar_sensor_ = std::static_pointer_cast<carla::client::Sensor>(
                world_->SpawnActor(lidar_blueprint, transform, ego_.get()));
        if (!semantic_lidar_sensor_) {
            return false;
        }
        semantic_lidar_queue_ = std::make_shared<FrameQueue<SemanticLidarFrame>>(config_.lidar_queue_size());
        owned_actors_.push_back(semantic_lidar_sensor_);
        semantic_lidar_sensor_->Listen([queue = semantic_lidar_queue_](auto data) { OnSemanticLidar(queue, data); });
    }
    return true;
}

bool CarlaCosimComponent::BuildRoute() {
    if (!world_.has_value() || !ego_ || !config_.route_enabled()) {
        return true;
    }
    auto map = world_->GetMap();
    auto start
            = map->GetWaypoint(ego_->GetLocation(), true, static_cast<int32_t>(carla::road::Lane::LaneType::Driving));
    if (!start) {
        return false;
    }
    using Waypoints = std::vector<carla::SharedPtr<carla::client::Waypoint>>;
    auto follow = [&](auto wp, double distance, bool backwards) {
        Waypoints path;
        const double step = config_.route_step_m();
        const size_t count = std::ceil(distance / step);
        for (size_t i = 0; i < count; ++i) {
            const double stride = std::min(step, distance - i * step);
            auto options = backwards ? wp->GetPrevious(stride) : wp->GetNext(stride);
            if (options.empty())
                break;
            // Python promotes CARLA's float yaw to double before subtracting.
            // At junctions a full turn in float can hide a small angle difference.
            const double yaw = wp->GetTransform().rotation.yaw;
            auto rank = [yaw](const auto& candidate) {
                const double turn = std::abs(std::remainder(candidate->GetTransform().rotation.yaw - yaw, 360.));
                return std::make_tuple(turn, candidate->GetRoadId(), candidate->GetSectionId(), candidate->GetLaneId());
            };
            wp = *std::min_element(
                    options.begin(), options.end(), [&](const auto& a, const auto& b) { return rank(a) < rank(b); });
            path.push_back(wp);
        }
        return path;
    };
    Waypoints mission;
    if (config_.route_end_enabled()) {
        const auto goal_location = carla::geom::Location(
                static_cast<float>(config_.route_end_x_m()),
                static_cast<float>(-config_.route_end_y_m()),
                ego_->GetLocation().z);
        auto goal = map->GetWaypoint(goal_location, true, static_cast<int32_t>(carla::road::Lane::LaneType::Driving));
        if (!goal
            || Distance2d(
                       goal->GetTransform().location.x,
                       -goal->GetTransform().location.y,
                       config_.route_end_x_m(),
                       config_.route_end_y_m())
                    > config_.route_snap_tolerance_m()) {
            AERROR << "Configured Compass destination is outside a CARLA driving lane";
            return false;
        }
        if (!BuildRouteToGoal(start, goal, &mission)) {
            return false;
        }
    } else {
        mission = follow(start, config_.route_distance_m(), false);
        mission.insert(mission.begin(), start);
    }
    if (mission.size() < 2) {
        AERROR << "CARLA route has fewer than two forward waypoints";
        return false;
    }
    auto tail = follow(start, config_.surface_behind_m(), true);
    std::reverse(tail.begin(), tail.end());
    auto apron = follow(mission.back(), config_.route_apron_m(), false);
    std::vector<carla::SharedPtr<carla::client::Waypoint>> all;
    all.reserve(tail.size() + mission.size() + apron.size());
    all.insert(all.end(), tail.begin(), tail.end());
    all.insert(all.end(), mission.begin(), mission.end());
    all.insert(all.end(), apron.begin(), apron.end());
    route_.clear();
    route_.reserve(all.size());
    double accumulated = 0.0;
    for (const auto& item : all) {
        const auto& transform = item->GetTransform();
        const auto point = CarlaToEnu(transform.location.x, transform.location.y, transform.location.z);
        RoutePoint route_point;
        route_point.x = point[0];
        route_point.y = point[1];
        route_point.z = point[2];
        route_point.heading = NormalizeAngle(-transform.rotation.yaw * kDegreesToRadians);
        route_point.lane_width = item->GetLaneWidth();
        if (!route_.empty()) {
            accumulated += Distance2d(route_point.x, route_point.y, route_.back().x, route_.back().y);
        }
        route_point.s = accumulated;
        route_.push_back(route_point);
    }
    const size_t goal_index = tail.size() + mission.size() - 1;
    if (goal_index >= route_.size()) {
        return false;
    }
    route_goal_s_ = route_[goal_index].s;
    route_goal_ = route_[goal_index];
    route_progress_s_ = route_[std::min(tail.size(), route_.size() - 1)].s;
    if (config_.route_end_enabled() && config_.has_route_end_heading_rad()) {
        route_goal_.heading = NormalizeAngle(config_.route_end_heading_rad());
    }
    has_route_goal_ = true;
    AINFO << "CARLA route built with " << route_.size() << " stations, destination at " << route_goal_.x << ", "
          << route_goal_.y;
    return true;
}

bool CarlaCosimComponent::BuildRouteToGoal(
        const carla::SharedPtr<carla::client::Waypoint>& start,
        const carla::SharedPtr<carla::client::Waypoint>& goal,
        std::vector<carla::SharedPtr<carla::client::Waypoint>>* path) {
    using Key = std::tuple<int, int, int, int>;
    using Node = std::pair<Key, carla::SharedPtr<carla::client::Waypoint>>;
    struct QueueItem {
        double priority;
        uint64_t order;
        double cost;
        Key key;
        bool operator>(const QueueItem& other) const {
            return std::tie(priority, order) > std::tie(other.priority, other.order);
        }
    };
    const double step = config_.route_step_m();
    const auto key_for = [step](const auto& waypoint) {
        return Key(
                waypoint->GetRoadId(),
                waypoint->GetSectionId(),
                waypoint->GetLaneId(),
                static_cast<int>(std::nearbyint(4.0 * waypoint->GetDistance() / step)));
    };
    const auto goal_location = goal->GetTransform().location;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> open;
    std::map<Key, double> costs;
    std::map<Key, Node> nodes;
    const Key initial = key_for(start);
    costs[initial] = 0.0;
    nodes[initial] = {Key{}, start};
    uint64_t order = 0;
    open.push({start->GetTransform().location.Distance(goal_location), order++, 0.0, initial});
    while (!open.empty() && nodes.size() < config_.route_search_limit()) {
        const auto current = open.top();
        open.pop();
        const auto cost_it = costs.find(current.key);
        if (cost_it == costs.end() || current.cost != cost_it->second) {
            continue;
        }
        const auto waypoint = nodes.at(current.key).second;
        if (waypoint->GetRoadId() == goal->GetRoadId() && waypoint->GetSectionId() == goal->GetSectionId()
            && waypoint->GetLaneId() == goal->GetLaneId()) {
            const double delta = goal->GetDistance() - waypoint->GetDistance();
            const double forward_delta = waypoint->GetLaneId() > 0 ? -delta : delta;
            if (forward_delta >= 0.0 && forward_delta <= step) {
                std::vector<carla::SharedPtr<carla::client::Waypoint>> result;
                auto cursor = current.key;
                while (cursor != initial) {
                    result.push_back(nodes.at(cursor).second);
                    cursor = nodes.at(cursor).first;
                }
                result.push_back(start);
                std::reverse(result.begin(), result.end());
                if (forward_delta > 1.0e-4) {
                    result.push_back(goal);
                }
                *path = std::move(result);
                return path->size() >= 2;
            }
        }
        for (const auto& candidate : waypoint->GetNext(step)) {
            const Key next = key_for(candidate);
            const double new_cost = current.cost + step;
            const auto old = costs.find(next);
            if (old != costs.end() && new_cost >= old->second) {
                continue;
            }
            costs[next] = new_cost;
            nodes[next] = {current.key, candidate};
            const auto location = candidate->GetTransform().location;
            const double heuristic = location.Distance(goal_location);
            open.push({new_cost + heuristic, order++, new_cost, next});
        }
    }
    AERROR << "No forward CARLA route to configured destination";
    return false;
}

void CarlaCosimComponent::OnControl(const std::shared_ptr<ControlCommand>& message) {
    if (!message) {
        return;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    control_ = *message;
    feedback_ready_.notify_all();
}

void CarlaCosimComponent::OnPlanning(const std::shared_ptr<ADCTrajectory>& message) {
    if (!message) {
        return;
    }
    std::lock_guard<std::mutex> lock(planning_mutex_);
    planning_ = *message;
    plan_ready_.notify_all();
}

void CarlaCosimComponent::OnPlanningCommand(const std::shared_ptr<PlanningCommand>& message) {
    if (message)
        have_planning_command_ = true;
    if (!message || !message->has_lane_follow_command()) {
        return;
    }
    if (config_.relay_planning_command() && routing_writer_) {
        auto routing = std::make_shared<routing::RoutingResponse>();
        routing->CopyFrom(message->lane_follow_command());
        routing_writer_->Write(routing);
    }
}

bool CarlaCosimComponent::RouteEndConfigured() const {
    return config_.request_routing();
}

void CarlaCosimComponent::StartRouteRequester() {
    if (route_request_started_ || !RouteEndConfigured() || !lane_follow_client_) {
        return;
    }
    route_request_started_ = true;
    route_worker_ = std::thread(&CarlaCosimComponent::RouteRequester, this);
}

void CarlaCosimComponent::RouteRequester() {
    if (!lane_follow_client_) {
        return;
    }
    const auto deadline = std::chrono::steady_clock::now() + Seconds(config_.routing_timeout_s());
    auto retry = [&] {
        std::unique_lock<std::mutex> lock(control_mutex_);
        feedback_ready_.wait_until(lock, std::min(deadline, Steady::now() + Seconds(config_.routing_retry_s())), [&] {
            return stop_.load();
        });
    };
    int64_t command_id = 1;
    while (!stop_.load() && std::chrono::steady_clock::now() < deadline) {
        if (!lane_follow_client_->ServiceIsReady()) {
            retry();
            continue;
        }
        auto request = std::make_shared<external_command::LaneFollowCommand>();
        const double cyber_time = cyber::Time::Now().ToSecond();
        request->mutable_header()->set_timestamp_sec(cyber_time > 0 ? cyber_time : current_timestamp_.load());
        request->mutable_header()->set_module_name("carla_cosim");
        request->set_command_id(command_id++);
        request->set_is_start_pose_set(false);
        request->mutable_end_pose()->set_x(routing_goal_.x);
        request->mutable_end_pose()->set_y(routing_goal_.y);
        request->mutable_end_pose()->set_heading(routing_goal_.heading);
        request->set_target_speed(config_.route_target_speed_mps());
        try {
            auto future = lane_follow_client_->AsyncSendRequest(request);
            const auto response_by = std::min(deadline, Steady::now() + Seconds(config_.routing_response_timeout_s()));
            while (!stop_ && Steady::now() < response_by
                   && future.wait_until(std::min(response_by, Steady::now() + std::chrono::milliseconds(50)))
                           != std::future_status::ready) {
            }
            if (stop_)
                return;
            auto response
                    = future.wait_for(std::chrono::seconds(0)) == std::future_status::ready ? future.get() : nullptr;
            if (response
                && (response->status() == external_command::RUNNING
                    || response->status() == external_command::FINISHED)) {
                AINFO << "CARLA route request accepted by Apollo: " << response->message();
                return;
            }
            if (response) {
                AWARN << "CARLA route request rejected: " << response->message();
            }
        } catch (const std::exception& error) {
            AWARN << "CARLA route request failed: " << error.what();
        }
        retry();
    }
    if (!stop_.load()) {
        AERROR << "CARLA route request was not accepted before timeout";
    }
}

bool CarlaCosimComponent::LoadTrafficLightMap() {
    if (!config_.publish_traffic_lights()) {
        return true;
    }
    if (!world_.has_value() || config_.map_file().empty()) {
        AERROR << "Traffic light publishing requires map_file";
        return false;
    }
    std::ifstream stream(config_.map_file());
    if (!stream) {
        AERROR << "Cannot read Apollo base map for traffic lights: " << config_.map_file();
        return false;
    }
    const std::string text((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
    const std::regex signal_pattern("signal\\s*\\{\\s*id\\s*\\{\\s*id:\\s*\"([^\"]+)\"");
    std::map<std::string, std::vector<std::string>> signal_ids;
    for (std::sregex_iterator it(text.begin(), text.end(), signal_pattern), end; it != end; ++it) {
        const std::string id = (*it)[1].str();
        const auto separator = id.rfind('_');
        if (!id.empty()) {
            signal_ids[id.substr(separator == std::string::npos ? 0 : separator + 1)].push_back(id);
        }
    }
    traffic_lights_.clear();
    const auto actors = world_->GetActors()->Filter("traffic.traffic_light");
    for (const auto& actor : *actors) {
        auto light = std::dynamic_pointer_cast<carla::client::TrafficLight>(actor);
        if (!light) {
            continue;
        }
        const auto opendrive_id = light->GetOpenDRIVEID();
        const auto mapped = signal_ids.find(opendrive_id);
        if (mapped == signal_ids.end()) {
            continue;
        }
        for (const auto& signal_id : mapped->second) {
            traffic_lights_.emplace_back(signal_id, light);
        }
    }
    AINFO << "Mapped " << traffic_lights_.size() << " CARLA traffic lights to Apollo signals";
    return true;
}

void CarlaCosimComponent::OnCamera(
        const std::shared_ptr<FrameQueue<ImageFrame>>& queue,
        const carla::SharedPtr<carla::sensor::SensorData>& data) {
    auto image = std::dynamic_pointer_cast<carla::sensor::data::Image>(data);
    if (!image) {
        return;
    }
    ImageFrame frame;
    frame.frame = image->GetFrame();
    frame.width = image->GetWidth();
    frame.height = image->GetHeight();
    frame.pixels = std::move(image);
    queue->Put(std::move(frame));
}

void CarlaCosimComponent::OnRawLidar(
        const std::shared_ptr<FrameQueue<LidarFrame>>& queue,
        const carla::SharedPtr<carla::sensor::SensorData>& data) {
    auto lidar = std::dynamic_pointer_cast<carla::sensor::data::LidarMeasurement>(data);
    if (!lidar) {
        return;
    }
    LidarFrame frame;
    frame.frame = lidar->GetFrame();
    frame.timestamp = lidar->GetTimestamp();
    frame.transform = carla::geom::Transform(
            carla::geom::Location(lidar->GetSensorTransform().location), lidar->GetSensorTransform().rotation);
    frame.points.assign(lidar->begin(), lidar->end());
    queue->Put(std::move(frame));
}

void CarlaCosimComponent::OnSemanticLidar(
        const std::shared_ptr<FrameQueue<SemanticLidarFrame>>& queue,
        const carla::SharedPtr<carla::sensor::SensorData>& data) {
    auto lidar = std::dynamic_pointer_cast<carla::sensor::data::SemanticLidarMeasurement>(data);
    if (!lidar) {
        return;
    }
    SemanticLidarFrame frame;
    frame.frame = lidar->GetFrame();
    frame.timestamp = lidar->GetTimestamp();
    frame.transform = carla::geom::Transform(
            carla::geom::Location(lidar->GetSensorTransform().location), lidar->GetSensorTransform().rotation);
    frame.points.assign(lidar->begin(), lidar->end());
    queue->Put(std::move(frame));
}

void CarlaCosimComponent::ApplyControl() {
    if (config_.driver() == CarlaCosimConfig::AUTOPILOT)
        return;
    if (Lockstep()) {
        ego_->ApplyControl(next_pedal_);
        return;
    }
    const double now = WallTime();
    carla::rpc::VehicleControl pedal;
    pedal.brake = 1.f;
    if (RouteEndConfigured() && simulation_elapsed_s_ < config_.startup_hold_s()) {
        if (tracking_) {
            const auto response
                    = client_->ApplyBatchSync({carla::rpc::Command::ApplyVehicleControl(ego_->GetId(), pedal)});
            if (!response.empty() && response.front().HasError()) {
                throw std::runtime_error("Cannot release Ackermann control during startup hold");
            }
            tracking_ = false;
        }
        ego_->ApplyControl(pedal);
        return;
    }
    std::optional<ControlCommand> command;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        command = control_;
    }
    if (command) {
        const double age = now - command->header().timestamp_sec();
        if (age >= 0. && age <= config_.control_timeout_s() && IsFinite(command->throttle())
            && IsFinite(command->brake()) && IsFinite(command->steering_target())) {
            pedal = ToPedals(*command);
        }
    }
    if (!command && config_.publish_compass() && !states_.empty()) {
        std::lock_guard<std::mutex> lock(planning_mutex_);
        if (planning_ && TrackPlanning(*planning_, now, &pedal)) {
            tracking_ = true;
            return;
        }
    }
    if (tracking_) {
        // Ackermann does not update LibCarla's sticky pedal cache.
        auto responses = client_->ApplyBatchSync({carla::rpc::Command::ApplyVehicleControl(ego_->GetId(), pedal)});
        if (responses.at(0).HasError())
            throw std::runtime_error("Cannot release Ackermann control");
        tracking_ = false;
    }
    ego_->ApplyControl(pedal);
}

bool CarlaCosimComponent::TrackPlanning(const ADCTrajectory& plan, double now, carla::rpc::VehicleControl* pedal) {
    std::lock_guard<std::mutex> lock(navigation_mutex_);
    const auto& tracker = config_.tracker();
    const double age = now - plan.header().timestamp_sec();
    const double nav_age = now - navigation_stamp_;
    if (plan.header().module_name() != tracker.module() || plan.estop().is_estop() || plan.gear() != Chassis::GEAR_DRIVE
        || !(age >= 0. && age <= tracker.max_age_s()) || !(nav_age >= 0. && nav_age <= tracker.max_age_s())
        || reached_goal_ || remaining_m_ <= tracker.stop_distance_m() || plan.trajectory_point_size() < 2
        || plan.trajectory_point().rbegin()->relative_time() <= age)
        return false;
    const auto& ego = states_.rbegin()->second.ego;
    if (!IsFinite(ego.x) || !IsFinite(ego.y) || !IsFinite(ego.heading) || !IsFinite(ego.speed))
        return false;
    const double lookahead = std::max(
            tracker.lookahead_min_m(), tracker.lookahead_base_m() + tracker.lookahead_s() * std::abs(ego.speed));
    const double c = std::cos(ego.heading), s = std::sin(ego.heading);
    double speed = plan.trajectory_point().rbegin()->v(), x = 0., y = 0.;
    bool have_speed = false;
    for (const auto& p : plan.trajectory_point()) {
        const auto& path = p.path_point();
        if (!p.has_path_point() || !IsFinite(path.x()) || !IsFinite(path.y()) || !IsFinite(p.relative_time())
            || !IsFinite(p.v()))
            return false;
        if (!have_speed && p.relative_time() >= age + tracker.speed_preview_s()) {
            speed = p.v();
            have_speed = true;
        }
        if (p.relative_time() < age || x >= lookahead)
            continue;
        const double dx = path.x() - ego.x, dy = path.y() - ego.y;
        if (c * dx + s * dy > tracker.min_forward_m()) {
            x = c * dx + s * dy;
            y = -s * dx + c * dy;
        }
    }
    const double stop_speed = std::sqrt(
            2. * tracker.decel_mps2()
            * std::max(
                    0.,
                    remaining_m_ - tracker.stop_distance_m()
                            - std::max(0., ego.speed) * (nav_age + tracker.reaction_s())));
    if (x <= tracker.min_forward_m() || speed <= tracker.stop_speed_mps())
        return false;
    const double limit = config_.max_wheel_steer_deg() * kDegreesToRadians;
    const double steer = std::clamp(-std::atan2(2. * config_.wheel_base_m() * y, x * x + y * y), -limit, limit);
    if (stop_speed <= tracker.stop_speed_mps() || ego.speed > stop_speed + tracker.overspeed_mps())
        return false;
    if (ego.speed > config_.route_target_speed_mps() + tracker.overspeed_mps()) {
        pedal->steer = steer / limit;
        return false;
    }
    carla::rpc::VehicleAckermannControl target;
    target.steer = steer;
    target.speed = std::min({speed, stop_speed, config_.route_target_speed_mps()});
    ego_->ApplyAckermannControl(target);
    return true;
}

void CarlaCosimComponent::PublishClock(double timestamp) {
    if (!clock_writer_) {
        return;
    }
    auto clock = std::make_shared<cyber::proto::Clock>();
    clock->set_clock(static_cast<uint64_t>(std::llround(timestamp * 1.0e9)));
    clock_writer_->Write(clock);
}

std::array<double, 9> CarlaCosimComponent::BodyRotation(const carla::geom::Transform& transform) {
    const auto matrix = transform.GetMatrix();
    const std::array<double, 9> carla_rotation
            = {matrix[0], matrix[1], matrix[2], matrix[4], matrix[5], matrix[6], matrix[8], matrix[9], matrix[10]};
    // Mirror CARLA y-right into Apollo y-left in both parent and body frames.
    return {carla_rotation[0],
            -carla_rotation[1],
            carla_rotation[2],
            -carla_rotation[3],
            carla_rotation[4],
            -carla_rotation[5],
            carla_rotation[6],
            -carla_rotation[7],
            carla_rotation[8]};
}

std::array<double, 4> CarlaCosimComponent::Quaternion(const std::array<double, 9>& r) {
    double w;
    double x;
    double y;
    double z;
    const double trace = r[0] + r[4] + r[8];
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        w = 0.25 * s;
        x = (r[7] - r[5]) / s;
        y = (r[2] - r[6]) / s;
        z = (r[3] - r[1]) / s;
    } else if (r[0] > r[4] && r[0] > r[8]) {
        const double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
        w = (r[7] - r[5]) / s;
        x = 0.25 * s;
        y = (r[1] + r[3]) / s;
        z = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
        const double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
        w = (r[2] - r[6]) / s;
        x = (r[1] + r[3]) / s;
        y = 0.25 * s;
        z = (r[5] + r[7]) / s;
    } else {
        const double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
        w = (r[3] - r[1]) / s;
        x = (r[2] + r[6]) / s;
        y = (r[5] + r[7]) / s;
        z = 0.25 * s;
    }
    const double norm = std::sqrt(w * w + x * x + y * y + z * z);
    if (norm <= 0.0) {
        return {1.0, 0.0, 0.0, 0.0};
    }
    w /= norm;
    x /= norm;
    y /= norm;
    z /= norm;
    if (w < 0.0) {
        w = -w;
        x = -x;
        y = -y;
        z = -z;
    }
    return {w, x, y, z};
}

void CarlaCosimComponent::SetPoint(apollo::common::Point3D* point, double x, double y, double z) {
    point->set_x(x);
    point->set_y(y);
    point->set_z(z);
}

void CarlaCosimComponent::SetPoint(apollo::common::PointENU* point, double x, double y, double z) {
    point->set_x(x);
    point->set_y(y);
    point->set_z(z);
}

void CarlaCosimComponent::SetHeader(
        apollo::common::Header* header,
        const std::string& module,
        double timestamp,
        uint64_t sequence) {
    header->set_module_name(module);
    header->set_timestamp_sec(timestamp);
    header->set_sequence_num(static_cast<uint32_t>(sequence));
}

CarlaCosimComponent::EgoState CarlaCosimComponent::MakeEgoState(const carla::client::WorldSnapshot& snapshot) const {
    EgoState state;
    if (!ego_) {
        return state;
    }
    const auto ego_snapshot = snapshot.Find(ego_->GetId());
    if (!ego_snapshot.has_value()) {
        return state;
    }
    state.actor_transform = ego_snapshot->transform;
    carla::geom::Vector3D rear_axle(
            static_cast<float>(config_.rear_axle_x_m()), 0.0f, static_cast<float>(config_.rig_origin_height_m()));
    state.actor_transform.TransformPoint(rear_axle);
    const auto position = CarlaToEnu(rear_axle.x, rear_axle.y, rear_axle.z);
    state.x = position[0];
    state.y = position[1];
    state.z = position[2];
    state.world_from_flu = BodyRotation(ego_snapshot->transform);
    state.heading = NormalizeAngle(std::atan2(state.world_from_flu[3], state.world_from_flu[0]));
    const auto velocity = CarlaVectorToEnu(ego_snapshot->velocity);
    state.velocity = ego_snapshot->velocity;
    state.velocity.x = static_cast<float>(velocity[0]);
    state.velocity.y = static_cast<float>(velocity[1]);
    state.velocity.z = static_cast<float>(velocity[2]);
    const auto acceleration = CarlaVectorToEnu(ego_snapshot->acceleration);
    state.acceleration = ego_snapshot->acceleration;
    state.acceleration.x = static_cast<float>(acceleration[0]);
    state.acceleration.y = static_cast<float>(acceleration[1]);
    state.acceleration.z = static_cast<float>(acceleration[2]);
    const auto angular = CarlaVectorToEnu(ego_snapshot->angular_velocity);
    state.angular_velocity = ego_snapshot->angular_velocity;
    state.angular_velocity.x = static_cast<float>(angular[0] * kDegreesToRadians);
    state.angular_velocity.y = static_cast<float>(angular[1] * kDegreesToRadians);
    state.angular_velocity.z = static_cast<float>(-angular[2] * kDegreesToRadians);
    const auto& origin = state.actor_transform.location;
    const double dx = state.x - origin.x, dy = state.y + origin.y, dz = state.z - origin.z;
    const auto& w = state.angular_velocity;
    state.velocity.x += w.y * dz - w.z * dy;
    state.velocity.y += w.z * dx - w.x * dz;
    state.velocity.z += w.x * dy - w.y * dx;
    state.speed = state.velocity.x * state.world_from_flu[0] + state.velocity.y * state.world_from_flu[3]
            + state.velocity.z * state.world_from_flu[6];
    return state;
}

CarlaCosimComponent::Feedback CarlaCosimComponent::SampleFeedback() const {
    const auto control = Lockstep() && config_.driver() == CarlaCosimConfig::APOLLO ? next_pedal_ : ego_->GetControl();
    double steering_percentage = -control.steer * 100.0;
    if (ego_ && measured_max_steer_deg_ > 0.0) {
        const double front_left = ego_->GetWheelSteerAngle(carla::client::Vehicle::WheelLocation::FL_Wheel);
        const double front_right = ego_->GetWheelSteerAngle(carla::client::Vehicle::WheelLocation::FR_Wheel);
        steering_percentage = -100. * BicycleAngle(front_left, front_right) / measured_max_steer_deg_;
    }
    return {control, steering_percentage};
}

void CarlaCosimComponent::PublishState(
        const carla::client::WorldSnapshot& snapshot,
        double timestamp,
        uint64_t sequence,
        const Feedback& feedback,
        EgoState* state,
        Chassis* chassis,
        LocalizationEstimate* localization,
        TransformStampeds* tf) {
    *state = MakeEgoState(snapshot);
    SetHeader(localization->mutable_header(), "localization", timestamp, sequence);
    localization->set_measurement_time(timestamp);
    const auto& r = state->world_from_flu;
    const std::array<double, 9> orientation_rfu = {-r[1], r[0], r[2], -r[4], r[3], r[5], -r[7], r[6], r[8]};
    const auto quaternion = Quaternion(orientation_rfu);
    auto* pose = localization->mutable_pose();
    SetPoint(pose->mutable_position(), state->x, state->y, state->z);
    SetPoint(pose->mutable_linear_velocity(), state->velocity.x, state->velocity.y, state->velocity.z);
    SetPoint(pose->mutable_linear_acceleration(), state->acceleration.x, state->acceleration.y, state->acceleration.z);
    SetPoint(
            pose->mutable_angular_velocity(),
            state->angular_velocity.x,
            state->angular_velocity.y,
            state->angular_velocity.z);
    pose->mutable_orientation()->set_qw(quaternion[0]);
    pose->mutable_orientation()->set_qx(quaternion[1]);
    pose->mutable_orientation()->set_qy(quaternion[2]);
    pose->mutable_orientation()->set_qz(quaternion[3]);
    auto to_vrf = [&](const carla::geom::Vector3D& v, common::Point3D* out) {
        const auto& a = orientation_rfu;
        SetPoint(
                out,
                a[0] * v.x + a[3] * v.y + a[6] * v.z,
                a[1] * v.x + a[4] * v.y + a[7] * v.z,
                a[2] * v.x + a[5] * v.y + a[8] * v.z);
    };
    to_vrf(state->acceleration, pose->mutable_linear_acceleration_vrf());
    to_vrf(state->angular_velocity, pose->mutable_angular_velocity_vrf());
    pose->mutable_euler_angles()->set_x(state->actor_transform.rotation.pitch * kDegreesToRadians);
    pose->mutable_euler_angles()->set_y(state->actor_transform.rotation.roll * kDegreesToRadians);
    pose->set_heading(state->heading);
    pose->mutable_euler_angles()->set_z(NormalizeAngle(state->heading - kPi / 2.0));

    const auto& control = feedback.pedals;
    const auto steering_percentage = feedback.steering_pct;
    SetHeader(chassis->mutable_header(), "chassis", timestamp, sequence);
    chassis->set_engine_started(true);
    chassis->set_speed_mps(static_cast<float>(std::abs(state->speed)));
    chassis->set_throttle_percentage(control.throttle * 100.0f);
    chassis->set_brake_percentage(control.brake * 100.0f);
    chassis->set_steering_percentage(static_cast<float>(steering_percentage));
    chassis->set_throttle_percentage_cmd(control.throttle * 100.0f);
    chassis->set_brake_percentage_cmd(control.brake * 100.0f);
    chassis->set_steering_percentage_cmd(-control.steer * 100.0f);
    chassis->set_parking_brake(control.hand_brake);
    chassis->set_driving_mode(Chassis::COMPLETE_AUTO_DRIVE);
    chassis->set_error_code(Chassis::NO_ERROR);
    chassis->set_gear_location(control.reverse ? Chassis::GEAR_REVERSE : Chassis::GEAR_DRIVE);

    SetHeader(tf->mutable_header(), "localization", timestamp, sequence);
    auto* transform = tf->add_transforms();
    transform->mutable_header()->set_timestamp_sec(timestamp);
    transform->mutable_header()->set_frame_id(config_.world_frame());
    transform->set_child_frame_id(config_.localization_frame());
    SetPoint(transform->mutable_transform()->mutable_translation(), state->x, state->y, state->z);
    transform->mutable_transform()->mutable_rotation()->set_qw(quaternion[0]);
    transform->mutable_transform()->mutable_rotation()->set_qx(quaternion[1]);
    transform->mutable_transform()->mutable_rotation()->set_qy(quaternion[2]);
    transform->mutable_transform()->mutable_rotation()->set_qz(quaternion[3]);

    if (config_.publish_raw_lidar()) {
        auto* lidar_tf = tf->add_transforms();
        lidar_tf->mutable_header()->set_timestamp_sec(timestamp);
        lidar_tf->mutable_header()->set_sequence_num(sequence);
        lidar_tf->mutable_header()->set_frame_id(config_.localization_frame());
        lidar_tf->set_child_frame_id(config_.raw_lidar().frame_id());
        SetPoint(
                lidar_tf->mutable_transform()->mutable_translation(),
                raw_mount_.y,
                raw_mount_.x - config_.rear_axle_x_m(),
                raw_mount_.z - config_.rig_origin_height_m());
        auto* q = lidar_tf->mutable_transform()->mutable_rotation();
        carla::geom::Transform mount;
        mount.rotation
                = {float(config_.raw_lidar().mount_pitch_deg()),
                   float(config_.raw_lidar().mount_yaw_deg()),
                   float(config_.raw_lidar().mount_roll_deg())};
        const auto r = BodyRotation(mount);
        const auto quat = Quaternion({-r[3], -r[4], -r[5], r[0], r[1], r[2], r[6], r[7], r[8]});
        q->set_qw(quat[0]);
        q->set_qx(quat[1]);
        q->set_qy(quat[2]);
        q->set_qz(quat[3]);
    }
    if (tf_writer_)
        tf_writer_->Write(std::make_shared<TransformStampeds>(*tf));
    if (chassis_writer_)
        chassis_writer_->Write(std::make_shared<Chassis>(*chassis));
    if (localization_writer_)
        localization_writer_->Write(std::make_shared<LocalizationEstimate>(*localization));
}

std::shared_ptr<Image> CarlaCosimComponent::MakeImage(
        const CameraConfig& camera,
        const ImageFrame& frame,
        double timestamp,
        uint64_t sequence,
        unsigned scale,
        unsigned downsample) const {
    const uint32_t crop_x = camera.crop_x() * scale, crop_y = camera.crop_y() * scale;
    const uint32_t width = camera.width() * scale / downsample, height = camera.height() * scale / downsample;
    if (frame.width != camera.render_width() * scale || frame.height != camera.render_height() * scale
        || frame.pixels->size() != size_t(frame.width) * frame.height) {
        return nullptr;
    }
    auto result = std::make_shared<Image>();
    SetHeader(result->mutable_header(), camera.name(), timestamp, sequence);
    result->mutable_header()->set_frame_id(camera.name());
    result->mutable_header()->set_camera_timestamp(std::llround(timestamp * 1e9));
    result->set_frame_id(camera.name());
    result->set_measurement_time(timestamp);
    result->set_width(width);
    result->set_height(height);
    result->set_encoding("bgr8");
    result->set_step(width * 3);
    const size_t output_bytes = static_cast<size_t>(width) * height * 3;
    std::string bytes;
    bytes.resize(output_bytes + 4);
    const auto* source = frame.pixels->data();
    auto* destination = reinterpret_cast<uint8_t*>(bytes.data());
    static const auto srgb = [] {
        std::array<uint8_t, 256> table{};
        for (size_t i = 0; i < table.size(); ++i) {
            const double linear = static_cast<double>(i) / 255.0;
            const double value = linear <= 0.0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
            table[i] = static_cast<uint8_t>(std::clamp(std::llround(value * 255.0), 0LL, 255LL));
        }
        return table;
    }();
    const bool srgb_output = camera.has_camera_srgb() ? camera.camera_srgb() : config_.camera_srgb();
    if (downsample == 1) {
#if defined(__SSSE3__)
        if (!srgb_output) {
            for (uint32_t y = 0; y < height; ++y) {
                const auto* row = source + size_t(crop_y + y) * frame.width + crop_x;
                BgraToBgr(row, destination + size_t(y) * width * 3, width);
            }
            bytes.resize(output_bytes);
            result->mutable_data()->swap(bytes);
            return result;
        }
#endif
        for (uint32_t y = 0; y < height; ++y) {
            const auto* row = source + size_t(crop_y + y) * frame.width + crop_x;
            if (srgb_output) {
                for (uint32_t x = 0; x < width; ++x) {
                    const auto& p = row[x];
                    *destination++ = srgb[p.b];
                    *destination++ = srgb[p.g];
                    *destination++ = srgb[p.r];
                }
            } else {
                for (uint32_t x = 0; x < width; ++x) {
                    const auto& p = row[x];
                    *destination++ = p.b;
                    *destination++ = p.g;
                    *destination++ = p.r;
                }
            }
        }
        bytes.resize(output_bytes);
        result->mutable_data()->swap(bytes);
        return result;
    }
    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            const auto index = size_t(crop_y + y * downsample) * frame.width + crop_x + x * downsample;
            std::array<unsigned, 3> bgr{source[index].b, source[index].g, source[index].r};
            if (downsample == 2) {
                for (auto offset : {1U, frame.width, frame.width + 1}) {
                    const auto& pixel = source[index + offset];
                    bgr[0] += pixel.b;
                    bgr[1] += pixel.g;
                    bgr[2] += pixel.r;
                }
                for (auto& v : bgr)
                    v = (v + 2) / 4;
            }
            for (int i = 0; i < 3; ++i)
                destination[(size_t(y) * width + x) * 3 + i] = srgb_output ? srgb[bgr[i]] : bgr[i];
        }
    }
    bytes.resize(output_bytes);
    result->mutable_data()->swap(bytes);
    return result;
}

void CarlaCosimComponent::FindCameraPhase() {
    // Learn the phase only from frames shared by the complete rig. The GPU
    // callbacks run independently of the synchronous physics tick.
    uint64_t first = 0, last = 0;
    for (uint64_t i = 0; i < 2 * camera_period_ticks_; ++i) {
        last = world_->Tick(client_->GetTimeout());
        if (i == 0)
            first = last;
        ++sequence_;
    }
    std::map<uint64_t, size_t> counts;
    const auto deadline = Steady::now() + Seconds(config_.camera_phase_timeout_s());
    do {
        for (auto& camera : cameras_) {
            while (auto sample = camera.queue->PopThrough(last)) {
                if (sample->frame >= first)
                    ++counts[sample->frame];
            }
        }
        std::vector<uint64_t> common;
        for (const auto& [frame, count] : counts)
            if (count == cameras_.size())
                common.push_back(frame);
        if (common.size() >= 2) {
            if (common[1] - common[0] != camera_period_ticks_)
                throw std::runtime_error("CARLA camera period mismatch");
            camera_phase_ = common[0];
            AINFO << "Camera phase at CARLA frame " << common[0] << ", period " << camera_period_ticks_ << " ticks";
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (Steady::now() < deadline && !cyber::IsShutdown());
    throw std::runtime_error("Camera rig did not capture two common frames during phase calibration");
}

bool CarlaCosimComponent::PublishGroup(const CameraPublishJob& job) {
    struct Converted {
        std::shared_ptr<Image> image, preview;
    };
    std::vector<std::future<Converted>> tasks;
    // Each camera has its own queue. Join the complete capture before publishing
    // anything so the rear trigger can never start planning with a partial rig.
    for (const auto& camera : cameras_) {
        auto convert = [this, cam = &camera, job] {
            const auto capture_start = Steady::now();
            auto image = cam->queue->Take(job.frame, job.deadline);
            camera_capture_ns_.fetch_add(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now() - capture_start).count());
            if (!image)
                return Converted{};
            const auto& spec = cam->config;
            const bool hd = config_.dreamview_hd() && spec.name() == config_.preview_camera();
            const auto convert_start = Steady::now();
            auto converted = Converted{
                    MakeImage(spec, *image, job.stamp, job.sequence, hd ? 2 : 1, hd ? 2 : 1),
                    hd ? MakeImage(spec, *image, job.stamp, job.sequence, 2) : nullptr};
            camera_convert_ns_.fetch_add(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now() - convert_start).count());
            return converted;
        };
        tasks.emplace_back(image_pool_->Enqueue(std::move(convert)));
    }
    using Output = std::pair<std::string, std::shared_ptr<Image>>;
    std::vector<Output> group;
    std::optional<Output> trigger, preview;
    bool complete = true;
    for (size_t i = 0; i < tasks.size(); ++i) {
        auto result = tasks[i].get();
        const auto& camera = cameras_[i].config;
        if (!result.image) {
            complete = false;
            if (++missing_images_ <= 8)
                AWARN << "Missing " << camera.name() << " capture " << job.frame
                      << ", next queued=" << cameras_[i].queue->NextFrame().value_or(0);
        } else if (camera.name() == config_.trigger_camera())
            trigger.emplace(camera.channel(), std::move(result.image));
        else
            group.emplace_back(camera.channel(), std::move(result.image));
        if (result.preview)
            preview.emplace(config_.preview_channel(), std::move(result.preview));
    }
    if (!complete)
        return false;
    if (!Lockstep() && Steady::now() > job.deadline) {
        ++late_images_;
        return false;
    }
    if (preview)
        group.push_back(std::move(*preview));
    std::unique_lock<std::mutex> lock(camera_publish_mutex_);
    if (camera_publish_condition_.wait_until(lock, job.publish_at, [this] { return camera_stop_.load(); }))
        return false;
    lock.unlock();
    const auto write_start = Steady::now();
    // All cameras already share the same capture. Publish the non-trigger
    // channels concurrently, then publish the trigger last so downstream
    // consumers still observe a complete rig.
    std::vector<std::future<void>> writes;
    writes.reserve(group.size());
    for (auto& [channel, image] : group) {
        auto writer = camera_writers_.at(channel);
        writes.emplace_back(image_pool_->Enqueue(
                [writer, image = std::move(image)] { writer->Write(image); }));
    }
    for (auto& write : writes) {
        write.get();
    }
    if (trigger) {
        camera_writers_.at(trigger->first)->Write(trigger->second);
    }
    camera_write_ns_.fetch_add(
            std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now() - write_start).count());
    if (job.truth)
        truth_writer_->Write(job.truth);
    ++camera_groups_;
    return true;
}

template <typename T>
std::optional<uint64_t> CarlaCosimComponent::FrameQueue<T>::NextFrame() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (frames_.empty())
        return std::nullopt;
    return frames_.front().frame;
}

void CarlaCosimComponent::ResyncCameras(uint64_t missed) {
    if (!config_.camera_resync_on_miss())
        return;
    const auto phase = camera_phase_.load();
    if (missed < phase || (missed - phase) % camera_period_ticks_)
        return;
    // A slow conversion or a full writer queue does not change capture phase.
    // Recover from a real phase slip using a later frame from the sensor.
    for (const auto& camera : cameras_) {
        auto next = camera.queue->NextFrame();
        if (next && *next > missed) {
            camera_phase_ = *next;
            return;
        }
    }
    if (Lockstep())
        camera_phase_ = missed + 1;
}

void CarlaCosimComponent::TruthLoop() {
    try {
        for (;;) {
            std::unique_lock<std::mutex> lock(truth_mutex_);
            truth_ready_.wait(lock, [&] { return camera_stop_.load() || !truth_jobs_.empty(); });
            if (truth_jobs_.empty())
                return;
            auto job = std::move(truth_jobs_.front());
            truth_jobs_.pop_front();
            lock.unlock();
            truth_writer_->Write(
                    MakeTruthObstacles(job.snapshot, job.ego, job.stamp, job.sequence, "carla_ground_truth"));
        }
    } catch (const std::exception& e) {
        StopWithError(e);
    }
}

bool CarlaCosimComponent::PublishCameras(
        uint64_t frame,
        const carla::client::WorldSnapshot& snapshot,
        const CaptureState& capture) {
    if (chase_) {
        std::optional<ImageFrame> latest;
        while (auto next = chase_->queue->PopThrough(frame))
            latest = std::move(next);
        if (latest && states_.count(latest->frame)) {
            const auto& h = states_.at(latest->frame).localization.header();
            std::lock_guard<std::mutex> lock(chase_mutex_);
            chase_job_ = ChaseJob{std::move(*latest), h.timestamp_sec(), h.sequence_num()};
            chase_ready_.notify_one();
        }
    }
    const auto phase = camera_phase_.load();
    if (cameras_.empty() || frame < phase || (frame - phase) % camera_period_ticks_)
        return false;
    auto now = Steady::now();
    const auto& h = capture.localization.header();
    const bool pipelined = Lockstep() && config_.driver() == CarlaCosimConfig::AUTOPILOT;
    CameraPublishJob job{
            frame,
            h.sequence_num(),
            h.timestamp_sec(),
            now + Seconds(config_.camera_wait_timeout_s()),
            now + Seconds(pipelined ? config_.camera_playout_delay_s() : 0),
            nullptr};
    if (truth_writer_ && !config_.has_truth_period_s()) {
        if (truth_worker_.joinable()) {
            std::lock_guard<std::mutex> lock(truth_mutex_);
            if (truth_jobs_.size() < config_.camera_job_limit()) {
                truth_jobs_.push_back({snapshot, capture.ego, job.stamp, job.sequence});
                truth_ready_.notify_one();
            } else
                ++truth_drops_;
        } else
            job.truth = MakeTruthObstacles(snapshot, capture.ego, job.stamp, job.sequence, "carla_ground_truth");
    }
    if (!camera_worker_.joinable()) {
        if (PublishGroup(job))
            return true;
        ++camera_drops_;
        ResyncCameras(frame);
        return false;
    }
    std::lock_guard<std::mutex> lock(camera_publish_mutex_);
    if (camera_publish_queue_.size() + camera_publishing_ >= config_.camera_job_limit()) {
        ++camera_drops_;
        ++queue_drops_;
        return false;
    }
    camera_publish_queue_.push_back(std::move(job));
    camera_publish_condition_.notify_one();
    return false;
}

void CarlaCosimComponent::PaceRenderer(uint64_t frame) {
    if (Lockstep() || cameras_.empty())
        return;
    const uint64_t limit = config_.has_camera_max_lead_ticks() ? config_.camera_max_lead_ticks() : camera_period_ticks_;
    if (!limit)
        return;
    std::unique_lock<std::mutex> lock(camera_publish_mutex_);
    if (!camera_publishing_ && camera_publish_queue_.empty())
        return;
    const auto oldest = camera_publishing_ ? active_capture_ : camera_publish_queue_.front().frame;
    if (frame < oldest || frame - oldest < limit)
        return;
    const auto deadline = camera_publishing_ ? active_deadline_ : camera_publish_queue_.front().deadline;
    // The native secondary can lag arbitrarily far behind a faster primary.
    // Let it finish the older group before advancing again. A missing sensor
    // still expires at the original wall deadline and cannot stop the clock.
    camera_publish_condition_.wait_until(lock, deadline, [&] {
        return stop_
                || ((!camera_publishing_ || active_capture_ != oldest)
                    && (camera_publish_queue_.empty() || camera_publish_queue_.front().frame != oldest));
    });
}

void CarlaCosimComponent::CameraPublisherLoop() {
    try {
        while (true) {
            std::unique_lock<std::mutex> lock(camera_publish_mutex_);
            camera_publish_condition_.wait(
                    lock, [this] { return camera_stop_.load() || !camera_publish_queue_.empty(); });
            if (camera_stop_)
                return;
            auto job = std::move(camera_publish_queue_.front());
            camera_publish_queue_.pop_front();
            camera_publishing_ = true;
            active_capture_ = job.frame;
            active_deadline_ = job.deadline;
            lock.unlock();
            if (!PublishGroup(job)) {
                ++camera_drops_;
                if (!Lockstep())
                    ResyncCameras(job.frame);
            }
            lock.lock();
            camera_publishing_ = false;
            camera_publish_condition_.notify_all();
        }
    } catch (const std::exception& e) {
        StopWithError(e);
    }
}

void CarlaCosimComponent::ChaseLoop() {
    try {
        while (true) {
            std::unique_lock<std::mutex> lock(chase_mutex_);
            chase_ready_.wait(lock, [this] { return camera_stop_.load() || chase_job_.has_value(); });
            if (camera_stop_)
                return;
            auto job = std::move(*chase_job_);
            chase_job_.reset();
            lock.unlock();
            if (auto msg = MakeImage(chase_->config, job.image, job.stamp, job.sequence))
                camera_writers_.at(chase_->config.channel())->Write(msg);
        }
    } catch (const std::exception& e) {
        StopWithError(e);
    }
}

std::shared_ptr<PointCloud> CarlaCosimComponent::MakeRawCloud(
        const LidarFrame& frame,
        double timestamp,
        uint64_t sequence) const {
    auto cloud = std::make_shared<PointCloud>();
    SetHeader(cloud->mutable_header(), "carla_ray_cast", timestamp, sequence);
    cloud->set_frame_id(config_.raw_lidar().frame_id());
    cloud->set_measurement_time(timestamp);
    cloud->set_height(1);
    cloud->mutable_header()->set_frame_id(config_.raw_lidar().frame_id());
    cloud->set_is_dense(true);
    const uint64_t stamp_ns = static_cast<uint64_t>(std::llround(timestamp * 1.0e9));
    for (const auto& point : frame.points) {
        if (!IsFinite(point.intensity) || !IsFinite(point.point.x) || !IsFinite(point.point.y)
            || !IsFinite(point.point.z)) {
            continue;
        }
        auto* output = cloud->add_point();
        output->set_x(point.point.x);
        output->set_y(-point.point.y);
        output->set_z(point.point.z);
        output->set_intensity(static_cast<uint32_t>(std::nearbyint(std::clamp(point.intensity, 0.f, 1.f) * 255.f)));
        output->set_timestamp(stamp_ns);
    }
    cloud->set_width(cloud->point_size());
    return cloud;
}

std::optional<CarlaCosimComponent::CaptureState> CarlaCosimComponent::LidarState(uint64_t frame, double period) {
    std::lock_guard<std::mutex> lock(states_mutex_);
    const auto found = states_.find(frame);
    const auto history = config_.has_lidar_history_ticks()
            ? config_.lidar_history_ticks()
            : std::max(16L, 3 * std::lround(period / config_.fixed_delta_s()));
    if (found == states_.end() || states_.rbegin()->first - frame >= uint64_t(history))
        return std::nullopt;
    return found->second;
}

void CarlaCosimComponent::LidarLoop(bool semantic) {
    uint64_t last = 0;
    try {
        while (!stop_) {
            if (semantic) {
                auto scan = semantic_lidar_queue_->WaitThrough();
                if (!scan)
                    return;
                if (scan->frame <= last)
                    continue;
                if (auto state = LidarState(scan->frame, config_.compass_lidar().sensor_tick_s())) {
                    last = scan->frame;
                    PublishCompass(*scan, *state);
                }
            } else {
                auto scan = raw_lidar_queue_->WaitThrough();
                if (!scan)
                    return;
                if (scan->frame <= last)
                    continue;
                if (auto state = LidarState(scan->frame, config_.raw_lidar().sensor_tick_s())) {
                    last = scan->frame;
                    const auto& h = state->localization.header();
                    raw_lidar_writer_->Write(MakeRawCloud(*scan, h.timestamp_sec(), h.sequence_num()));
                }
            }
        }
    } catch (const std::exception& e) {
        StopWithError(e);
    }
}

double CarlaCosimComponent::RouteProgress(double x, double y) {
    if (route_.size() < 2) {
        return 0.0;
    }
    const double low_s = std::max(0.0, route_progress_s_ - config_.project_behind_m());
    const double high_s = route_progress_s_ + config_.project_ahead_m();
    size_t first_index = 0;
    while (first_index + 1 < route_.size() && route_[first_index + 1].s < low_s) {
        ++first_index;
    }
    double best = std::numeric_limits<double>::max();
    double progress = route_progress_s_;
    for (size_t i = first_index; i + 1 < route_.size() && route_[i].s <= high_s; ++i) {
        const auto& first = route_[i];
        const auto& second = route_[i + 1];
        const double dx = second.x - first.x;
        const double dy = second.y - first.y;
        const double length2 = dx * dx + dy * dy;
        const double scale
                = std::clamp(((x - first.x) * dx + (y - first.y) * dy) / std::max(length2, 1.0e-9), 0.0, 1.0);
        const double px = first.x + scale * dx;
        const double py = first.y + scale * dy;
        const double distance = Distance2d(px, py, x, y);
        if (distance < best) {
            best = distance;
            progress = first.s + scale * std::sqrt(length2);
        }
    }
    route_progress_s_ = progress;
    return progress;
}

double CarlaCosimComponent::RouteRemaining(double x, double y) {
    if (route_.empty())
        return 0.;
    return std::max(0.0, route_goal_s_ - RouteProgress(x, y));
}

bool CarlaCosimComponent::SetRoutingGoal() {
    const auto start = ego_->GetLocation();
    if (config_.route_end_enabled() && config_.has_route_end_heading_rad()) {
        routing_goal_.x = config_.route_end_x_m();
        routing_goal_.y = config_.route_end_y_m();
        routing_goal_.heading = config_.route_end_heading_rad();
        return true;
    }
    auto location = start;
    if (config_.route_end_enabled()) {
        location.x = config_.route_end_x_m();
        location.y = -config_.route_end_y_m();
    }
    auto best = world_->GetMap()->GetWaypoint(location);
    if (!best)
        return false;
    auto current = best;
    double farthest = 0.;
    if (!config_.route_end_enabled()) {
        const double step = config_.mission_waypoint_step_m();
        for (double s = 0.; s < config_.route_distance_m(); s += step) {
            const auto next = current->GetNext(step);
            if (next.empty())
                break;
            current = next.front();
            const double distance = current->GetTransform().location.Distance(start);
            if (distance > farthest) {
                best = current;
                farthest = distance;
            }
        }
    }
    const auto tf = best->GetTransform();
    routing_goal_.x = config_.route_end_enabled() ? config_.route_end_x_m() : tf.location.x;
    routing_goal_.y = config_.route_end_enabled() ? config_.route_end_y_m() : -tf.location.y;
    routing_goal_.heading = -tf.rotation.yaw * kDegreesToRadians;
    return true;
}

CarlaCosimComponent::RoutePoint CarlaCosimComponent::InterpolateRoute(double s) const {
    if (s <= route_.front().s)
        return route_.front();
    if (s >= route_.back().s)
        return route_.back();
    auto it = std::upper_bound(
            route_.begin(), route_.end(), s, [](double value, const RoutePoint& p) { return value < p.s; });
    const auto& a = *(it - 1);
    const auto& b = *it;
    const double f = (s - a.s) / (b.s - a.s);
    return {a.x + f * (b.x - a.x),
            a.y + f * (b.y - a.y),
            a.z + f * (b.z - a.z),
            s,
            a.heading + f * std::remainder(b.heading - a.heading, 2 * kPi),
            a.lane_width + f * (b.lane_width - a.lane_width)};
}

std::vector<std::pair<double, double>> CarlaCosimComponent::RoutePreview() const {
    std::vector<std::pair<double, double>> preview;
    if (route_.empty())
        return preview;
    const double length = std::min(config_.route_preview_length_m(), std::max(0., route_.back().s - route_progress_s_));
    const size_t intervals = std::ceil(length / config_.route_step_m());
    for (size_t i = 0; i <= intervals; ++i) {
        const auto p = InterpolateRoute(route_progress_s_ + (intervals ? length * i / intervals : 0.));
        preview.emplace_back(p.x, p.y);
    }
    return preview;
}

void CarlaCosimComponent::EmitCompass(
        const CaptureState& capture,
        const PointCloud& surface,
        const PerceptionObstacles& obstacles,
        const perception::TrafficLightDetection* lights,
        double distance) {
    auto msg = std::make_shared<executor::CarlaPlanningFrame>();
    *msg->mutable_localization() = capture.localization;
    *msg->mutable_chassis() = capture.chassis;
    *msg->mutable_obstacles() = obstacles;
    *msg->mutable_drivable_surface() = surface;
    if (lights)
        *msg->mutable_traffic_lights() = *lights;
    msg->set_distance_to_destination_m(distance);
    msg->set_target_speed_mps(config_.route_target_speed_mps());
    for (auto [x, y] : RoutePreview()) {
        auto* p = msg->add_route_preview();
        p->set_x(x);
        p->set_y(y);
    }
    compass_writer_->Write(msg);
}

void CarlaCosimComponent::PublishRouteSurface(
        const CaptureState& capture,
        const carla::client::WorldSnapshot& snapshot) {
    const auto& h = capture.localization.header();
    const double distance = RouteRemaining(capture.ego.x, capture.ego.y);
    if (surface_points_.empty()) {
        const size_t n = std::max<size_t>(1, std::ceil(route_.back().s / config_.surface_spacing_m()));
        for (size_t i = 0; i <= n; ++i) {
            const auto p = InterpolateRoute(route_.back().s * i / n);
            const size_t across = std::max<size_t>(1, std::ceil(p.lane_width / config_.surface_spacing_m()));
            for (size_t j = 0; j <= across; ++j) {
                const double offset = p.lane_width * (double(j) / across - .5);
                drivers::PointXYZIT point;
                point.set_x(p.x - offset * std::sin(p.heading));
                point.set_y(p.y + offset * std::cos(p.heading));
                point.set_z(p.z);
                surface_points_.emplace_back(p.s, std::move(point));
            }
        }
    }
    PointCloud surface;
    SetHeader(surface.mutable_header(), "carla_drivable_surface", h.timestamp_sec(), h.sequence_num());
    surface.set_frame_id(config_.world_frame());
    surface.mutable_header()->set_frame_id(surface.frame_id());
    surface.set_measurement_time(h.timestamp_sec());
    surface.set_height(1);
    surface.set_is_dense(true);
    const auto begin = std::lower_bound(
            surface_points_.begin(),
            surface_points_.end(),
            route_progress_s_ - config_.surface_behind_m(),
            [](const auto& item, double s) { return item.first < s; });
    for (auto it = begin; it != surface_points_.end() && it->first <= route_progress_s_ + config_.surface_ahead_m();
         ++it)
        *surface.add_point() = it->second;
    surface.set_width(surface.point_size());
    if (traversable_writer_)
        traversable_writer_->Write(surface);
    std::shared_ptr<perception::TrafficLightDetection> lights;
    if (traffic_light_writer_) {
        lights = MakeTrafficLights(h.timestamp_sec(), h.sequence_num());
        traffic_light_writer_->Write(lights);
    }
    if (compass_writer_) {
        auto obstacles = MakeTruthObstacles(
                snapshot, capture.ego, h.timestamp_sec(), h.sequence_num(), "perception_obstacle");
        EmitCompass(capture, surface, *obstacles, lights.get(), distance);
    }
}

std::shared_ptr<PointCloud> CarlaCosimComponent::DecodeRoadCloud(
        const SemanticLidarFrame& frame,
        double timestamp,
        uint64_t sequence) {
    auto cloud = std::make_shared<PointCloud>();
    SetHeader(cloud->mutable_header(), "carla_semantic_lidar", timestamp, sequence);
    cloud->mutable_header()->set_frame_id(config_.compass_lidar().frame_id());
    cloud->set_frame_id(config_.compass_lidar().frame_id());
    cloud->set_measurement_time(timestamp);
    cloud->set_height(1);
    cloud->set_is_dense(true);
    const double cell_size = config_.compass_lidar().cell_size_m();
    using Cell = std::pair<int, int>;
    std::map<Cell, std::array<double, 3>> measured;
    const auto& params = config_.compass_lidar();
    const auto matrix = frame.transform.GetMatrix();
    const auto& origin = frame.transform.location;
    const double length = geometry_.length, radius = length + params.ground_margin_m();
    const double norm = std::hypot(matrix[0], matrix[4]);
    const double c = matrix[0] / norm, sn = -matrix[4] / norm;
    auto world_cell = [cell_size](const auto& xyz) -> Cell {
        return {std::floor(xyz[0] / cell_size), std::floor(xyz[1] / cell_size)};
    };
    for (auto it = ground_.begin(); it != ground_.end();) {
        auto& v = it->second;
        if (frame.timestamp < v.sim_time || frame.timestamp - v.sim_time > params.ground_history_s()
            || Distance2d(v.xyz[0], v.xyz[1], origin.x, -origin.y) > radius)
            it = ground_.erase(it);
        else
            ++it;
    }
    for (const auto& d : frame.points) {
        using Tag = carla::rpc::CityObjectLabel;
        const auto tag = static_cast<Tag>(d.object_tag);
        const auto& p = d.point;
        if ((tag != Tag::Roads && tag != Tag::RoadLines) || !IsFinite(p.x) || !IsFinite(p.y) || !IsFinite(p.z)
            || p.x < -params.road_behind_m() || p.x > params.road_ahead_m()
            || std::abs(p.y) > params.road_half_width_m())
            continue;
        // numpy.unique on the float32 scan sorts the cells and keeps their first hit.
        Cell cell{std::floor(p.x / float(cell_size)), std::floor(p.y / float(cell_size))};
        measured.try_emplace(cell, ScanToEnu(matrix, p));
    }
    std::set<Cell> observed;
    const auto stamp = static_cast<uint64_t>(std::nearbyint(timestamp * 1e9));
    auto append = [&](const auto& p, uint64_t ns) {
        auto* out = cloud->add_point();
        out->set_x(p[0]);
        out->set_y(p[1]);
        out->set_z(p[2]);
        out->set_timestamp(ns);
    };
    for (const auto& [cell, p] : measured) {
        append(p, stamp);
        const auto key = world_cell(p);
        observed.insert(key);
        if (Distance2d(p[0], p[1], origin.x, -origin.y) <= radius) {
            auto [it, added] = ground_.try_emplace(key);
            if (added)
                it->second.order = ground_order_++;
            it->second.xyz = p;
            it->second.stamp = stamp;
            it->second.sim_time = frame.timestamp;
        }
    }
    const double offset = params.mount_x_m() - (params.mount_x_from_bbox_front() ? 0. : length / 2.);
    std::vector<const GroundHit*> retained;
    if (!measured.empty())
        for (const auto& [key, v] : ground_) {
            if (observed.count(key))
                continue;
            const double dx = v.xyz[0] - origin.x, dy = v.xyz[1] + origin.y;
            const double along = dx * c + dy * sn;
            if (along >= -length - offset && along <= -offset && std::abs(-dx * sn + dy * c) <= geometry_.width / 2.)
                retained.push_back(&v);
        }
    std::sort(retained.begin(), retained.end(), [](auto a, auto b) { return a->order < b->order; });
    for (auto hit : retained)
        append(hit->xyz, hit->stamp);
    cloud->set_width(cloud->point_size());
    return cloud;
}

std::shared_ptr<PerceptionObstacles> CarlaCosimComponent::DecodeSemanticObstacles(
        const SemanticLidarFrame& frame,
        double timestamp,
        uint64_t sequence) {
    auto result = std::make_shared<PerceptionObstacles>();
    SetHeader(result->mutable_header(), "carla_semantic_lidar", timestamp, sequence);
    struct Bounds {
        double min_x = std::numeric_limits<double>::max();
        double min_y = std::numeric_limits<double>::max();
        double min_z = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double max_y = std::numeric_limits<double>::lowest();
        double max_z = std::numeric_limits<double>::lowest();
        std::map<uint32_t, unsigned> tags;
        double sum_x = 0., sum_y = 0.;
        size_t count = 0;
        void Add(const std::array<double, 3>& p, uint32_t tag) {
            min_x = std::min(min_x, p[0]);
            max_x = std::max(max_x, p[0]);
            min_y = std::min(min_y, p[1]);
            max_y = std::max(max_y, p[1]);
            min_z = std::min(min_z, p[2]);
            max_z = std::max(max_z, p[2]);
            ++tags[tag];
            ++count;
            sum_x += p[0];
            sum_y += p[1];
        }
    };
    const auto& params = config_.compass_lidar();
    std::map<uint32_t, Bounds> groups;
    using Cell = std::pair<int, int>;
    using Hit = std::pair<std::array<double, 3>, uint32_t>;
    std::map<Cell, std::vector<Hit>> anonymous;
    const auto matrix = frame.transform.GetMatrix();
    std::vector<Cell> anonymous_order;
    for (const auto& detection : frame.points) {
        if (detection.object_idx == ego_->GetId() || !IsFinite(detection.point.x) || !IsFinite(detection.point.y)
            || !IsFinite(detection.point.z) || detection.point.x < -params.obstacle_behind_m()
            || detection.point.x > params.obstacle_ahead_m()
            || std::abs(detection.point.y) > params.obstacle_half_width_m()) {
            continue;
        }
        const auto tag = static_cast<carla::rpc::CityObjectLabel>(detection.object_tag);
        if (tag != carla::rpc::CityObjectLabel::Car && tag != carla::rpc::CityObjectLabel::Truck
            && tag != carla::rpc::CityObjectLabel::Bus && tag != carla::rpc::CityObjectLabel::Motorcycle
            && tag != carla::rpc::CityObjectLabel::Bicycle && tag != carla::rpc::CityObjectLabel::Rider
            && tag != carla::rpc::CityObjectLabel::Pedestrians) {
            continue;
        }
        const auto enu = ScanToEnu(matrix, detection.point);
        if (detection.object_idx)
            groups[detection.object_idx].Add(enu, detection.object_tag);
        else {
            Cell key{std::floor(enu[0]), std::floor(enu[1])};
            auto [it, inserted] = anonymous.try_emplace(key);
            if (inserted)
                anonymous_order.push_back(key);
            it->second.emplace_back(enu, detection.object_tag);
        }
    }
    // Map meshes share instance ID zero. Group connected one-metre cells into separate obstacles.
    std::vector<std::pair<uint32_t, Bounds>> visible;
    for (auto seed : anonymous_order) {
        if (!anonymous.count(seed))
            continue;
        std::vector<Cell> todo{seed};
        Bounds bounds;
        while (!todo.empty()) {
            auto [x, y] = todo.back();
            todo.pop_back();
            auto cell = anonymous.find({x, y});
            if (cell == anonymous.end())
                continue;
            for (const auto& [position, tag] : cell->second)
                bounds.Add(position, tag);
            anonymous.erase(cell);
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy) {
                    if (anonymous.count({x + dx, y + dy}))
                        todo.emplace_back(x + dx, y + dy);
                }
        }
        auto x = static_cast<int>(std::floor(bounds.sum_x / bounds.count));
        auto y = static_cast<int>(std::floor(bounds.sum_y / bounds.count));
        visible.emplace_back((1u << 30) | ((x & 32767u) << 15) | (y & 32767u), std::move(bounds));
    }
    auto previous_tracks = std::move(semantic_tracks_);
    semantic_tracks_.clear();
    for (auto& [id, bounds] : groups)
        visible.emplace_back(id, std::move(bounds));
    for (const auto& [id, bounds] : visible) {
        const auto tag = std::max_element(bounds.tags.begin(), bounds.tags.end(), [](const auto& a, const auto& b) {
                             return a.second < b.second;
                         })->first;
        const double x = 0.5 * (bounds.min_x + bounds.max_x);
        const double y = 0.5 * (bounds.min_y + bounds.max_y);
        const double z = bounds.min_z;
        const double centre_z = .5 * (bounds.min_z + bounds.max_z);
        const double length = std::max(params.min_box_size_m(), bounds.max_x - bounds.min_x);
        const double width = std::max(params.min_box_size_m(), bounds.max_y - bounds.min_y);
        const double height = std::max(params.min_box_size_m(), bounds.max_z - bounds.min_z);
        auto* obstacle = result->add_perception_obstacle();
        obstacle->set_id(static_cast<int32_t>(id));
        SetPoint(obstacle->mutable_position(), x, y, centre_z);
        SetPoint(obstacle->mutable_anchor_point(), x, y, centre_z);
        obstacle->set_theta(0.0);
        obstacle->set_length(length);
        obstacle->set_width(width);
        obstacle->set_height(height);
        obstacle->set_timestamp(timestamp);
        obstacle->set_confidence(1.0);
        obstacle->set_tracking_time(0.0);
        if (tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Pedestrians)) {
            obstacle->set_type(PerceptionObstacle::PEDESTRIAN);
            obstacle->set_sub_type(PerceptionObstacle::ST_PEDESTRIAN);
        } else if (
                tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Bicycle)
                || tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Rider)
                || tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Motorcycle)) {
            obstacle->set_type(PerceptionObstacle::BICYCLE);
            obstacle->set_sub_type(
                    tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Motorcycle)
                            ? PerceptionObstacle::ST_MOTORCYCLIST
                            : PerceptionObstacle::ST_CYCLIST);
        } else {
            obstacle->set_type(PerceptionObstacle::VEHICLE);
            obstacle->set_sub_type(
                    tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Truck) ? PerceptionObstacle::ST_TRUCK
                            : tag == static_cast<uint32_t>(carla::rpc::CityObjectLabel::Bus)
                            ? PerceptionObstacle::ST_BUS
                            : PerceptionObstacle::ST_CAR);
        }
        AddFootprint(obstacle, x, y, z, 0.0, length, width);
        // Point3D uses NaN defaults in Apollo. Compass copies both fields
        // unconditionally, so initialize every semantic-lidar obstacle.
        obstacle->mutable_velocity()->set_x(0.0);
        obstacle->mutable_velocity()->set_y(0.0);
        obstacle->mutable_velocity()->set_z(0.0);
        obstacle->mutable_acceleration()->set_x(0.0);
        obstacle->mutable_acceleration()->set_y(0.0);
        obstacle->mutable_acceleration()->set_z(0.0);
        if (id & (1u << 30))
            continue;
        TrackState track{frame.timestamp, x, y, centre_z, frame.timestamp, {}};
        const auto previous = previous_tracks.find(id);
        if (previous != previous_tracks.end()) {
            const auto& old = previous->second;
            const double dt = frame.timestamp - old.timestamp;
            if (dt > 0 && dt <= params.track_gap_s()) {
                const auto w = params.velocity_history_weight();
                track.velocity
                        = {w * old.velocity[0] + (1. - w) * (x - old.x) / dt,
                           w * old.velocity[1] + (1. - w) * (y - old.y) / dt,
                           w * old.velocity[2] + (1. - w) * (centre_z - old.z) / dt};
                track.first_seen = old.first_seen;
            }
        }
        SetPoint(obstacle->mutable_velocity(), track.velocity[0], track.velocity[1], track.velocity[2]);
        obstacle->set_tracking_time(frame.timestamp - track.first_seen);
        semantic_tracks_.emplace(id, track);
    }
    return result;
}

void CarlaCosimComponent::PublishCompass(const SemanticLidarFrame& lidar, const CaptureState& capture) {
    const auto& state = capture.ego;
    const auto& localization = capture.localization;
    const auto& header = localization.header();
    auto surface = DecodeRoadCloud(lidar, header.timestamp_sec(), header.sequence_num());
    if (traversable_writer_)
        traversable_writer_->Write(surface);
    std::shared_ptr<perception::TrafficLightDetection> lights;
    if (config_.publish_traffic_lights()) {
        lights = MakeTrafficLights(header.timestamp_sec(), header.sequence_num());
        if (traffic_light_writer_) {
            traffic_light_writer_->Write(lights);
        }
    }
    if (!compass_writer_)
        return;
    auto obstacles = DecodeSemanticObstacles(lidar, header.timestamp_sec(), header.sequence_num());
    const double distance = has_route_goal_
            ? std::max(RouteRemaining(state.x, state.y), Distance2d(state.x, state.y, route_goal_.x, route_goal_.y))
            : 0.;
    {
        std::lock_guard<std::mutex> lock(navigation_mutex_);
        navigation_stamp_ = header.timestamp_sec();
        reached_goal_ |= distance <= config_.tracker().stop_distance_m();
        remaining_m_ = reached_goal_ ? 0. : distance;
    }
    EmitCompass(capture, *surface, *obstacles, lights.get(), distance);
}

std::pair<PerceptionObstacle::Type, PerceptionObstacle::SubType> CarlaCosimComponent::ClassifyActor(
        const std::string& type_id,
        int number_of_wheels) {
    const auto type = Lowercase(type_id);
    if (type.rfind("walker.", 0) == 0) {
        return {PerceptionObstacle::PEDESTRIAN, PerceptionObstacle::ST_PEDESTRIAN};
    }
    if (number_of_wheels == 2) {
        const bool motorcycle = type.find("yamaha") != std::string::npos || type.find("vespa") != std::string::npos
                || type.find("kawasaki") != std::string::npos || type.find("harley") != std::string::npos;
        return {PerceptionObstacle::BICYCLE,
                motorcycle ? PerceptionObstacle::ST_MOTORCYCLIST : PerceptionObstacle::ST_CYCLIST};
    }
    if (type.find("bus") != std::string::npos) {
        return {PerceptionObstacle::VEHICLE, PerceptionObstacle::ST_BUS};
    }
    if (type.find("truck") != std::string::npos || type.find("firetruck") != std::string::npos
        || type.find("carlacola") != std::string::npos || type.find("fuso") != std::string::npos
        || type.find("sprinter") != std::string::npos) {
        return {PerceptionObstacle::VEHICLE, PerceptionObstacle::ST_TRUCK};
    }
    return {PerceptionObstacle::VEHICLE, PerceptionObstacle::ST_CAR};
}

std::shared_ptr<perception::TrafficLightDetection> CarlaCosimComponent::MakeTrafficLights(
        double timestamp,
        uint64_t sequence) const {
    auto result = std::make_shared<perception::TrafficLightDetection>();
    SetHeader(result->mutable_header(), "perception_traffic_light", timestamp, sequence);
    result->set_contain_lights(!traffic_lights_.empty());
    for (const auto& [signal_id, light] : traffic_lights_) {
        if (!light) {
            continue;
        }
        auto* output = result->add_traffic_light();
        output->set_id(signal_id);
        output->set_confidence(1.0);
        output->set_tracking_time(1.0);
        switch (light->GetState()) {
        case carla::rpc::TrafficLightState::Red:
            output->set_color(perception::TrafficLight::RED);
            break;
        case carla::rpc::TrafficLightState::Yellow:
            output->set_color(perception::TrafficLight::YELLOW);
            break;
        case carla::rpc::TrafficLightState::Green:
            output->set_color(perception::TrafficLight::GREEN);
            break;
        case carla::rpc::TrafficLightState::Off:
            output->set_color(perception::TrafficLight::BLACK);
            break;
        default:
            output->set_color(perception::TrafficLight::UNKNOWN);
            break;
        }
    }
    return result;
}

std::shared_ptr<PerceptionObstacles> CarlaCosimComponent::MakeTruthObstacles(
        const carla::client::WorldSnapshot& snapshot,
        const EgoState& ego,
        double timestamp,
        uint64_t sequence,
        const std::string& module) {
    std::lock_guard<std::mutex> lock(truth_cache_mutex_);
    auto result = std::make_shared<PerceptionObstacles>();
    SetHeader(result->mutable_header(), module, timestamp, sequence);
    if (!world_.has_value()) {
        return result;
    }
    auto actors = world_->GetActors();
    std::unordered_set<uint32_t> live;
    for (const auto& actor : *actors) {
        if (!actor || actor->GetId() == ego_->GetId()) {
            continue;
        }
        const auto type = Lowercase(actor->GetTypeId());
        if (type.rfind("vehicle.", 0) != 0 && type.rfind("walker.", 0) != 0) {
            continue;
        }
        const auto actor_snapshot = snapshot.Find(actor->GetId());
        if (!actor_snapshot.has_value()) {
            continue;
        }
        const auto transform = actor_snapshot->transform;
        auto info = truth_static_.find(actor->GetId());
        if (info == truth_static_.end()) {
            int wheels = 4;
            for (const auto& attribute : actor->GetAttributes()) {
                if (attribute.GetId() == "number_of_wheels") {
                    try {
                        wheels = attribute.As<int>();
                    } catch (...) {
                        wheels = 4;
                    }
                    break;
                }
            }
            const auto box = actor->GetBoundingBox();
            const auto classification = ClassifyActor(type, wheels);
            TruthActorInfo cached;
            cached.type = classification.first;
            cached.sub_type = classification.second;
            cached.bbox_center = box.location;
            cached.bbox_extent = box.extent;
            info = truth_static_.emplace(actor->GetId(), cached).first;
        }
        const auto& cached = info->second;
        carla::geom::Vector3D center = cached.bbox_center;
        transform.TransformPoint(center);
        const auto center_enu = CarlaToEnu(center.x, center.y, center.z);
        if (Distance2d(center_enu[0], center_enu[1], ego.x, ego.y) > config_.truth_radius_m()) {
            continue;
        }
        live.insert(actor->GetId());
        const double first_seen = truth_first_seen_.emplace(actor->GetId(), timestamp).first->second;
        const double theta = -transform.rotation.yaw * kDegreesToRadians;
        const double length = 2.0 * cached.bbox_extent.x;
        const double width = 2.0 * cached.bbox_extent.y;
        const double height = 2.0 * cached.bbox_extent.z;
        auto* obstacle = result->add_perception_obstacle();
        obstacle->set_id(static_cast<int32_t>(actor->GetId()));
        SetPoint(obstacle->mutable_position(), center_enu[0], center_enu[1], center_enu[2]);
        SetPoint(obstacle->mutable_anchor_point(), center_enu[0], center_enu[1], center_enu[2]);
        obstacle->set_theta(theta);
        obstacle->set_length(length);
        obstacle->set_width(width);
        obstacle->set_height(height);
        const auto velocity = CarlaVectorToEnu(actor_snapshot->velocity);
        SetPoint(
                obstacle->mutable_velocity(),
                IsFinite(velocity[0]) ? velocity[0] : 0.0,
                IsFinite(velocity[1]) ? velocity[1] : 0.0,
                IsFinite(velocity[2]) ? velocity[2] : 0.0);
        const auto acceleration = CarlaVectorToEnu(actor_snapshot->acceleration);
        SetPoint(
                obstacle->mutable_acceleration(),
                IsFinite(acceleration[0]) ? acceleration[0] : 0.0,
                IsFinite(acceleration[1]) ? acceleration[1] : 0.0,
                IsFinite(acceleration[2]) ? acceleration[2] : 0.0);
        obstacle->set_timestamp(timestamp);
        obstacle->set_confidence(1.0);
        obstacle->set_type(cached.type);
        obstacle->set_sub_type(cached.sub_type);
        obstacle->set_tracking_time(timestamp - first_seen);
        AddFootprint(
                obstacle, center_enu[0], center_enu[1], center_enu[2] - cached.bbox_extent.z, theta, length, width);
    }
    for (auto it = truth_first_seen_.begin(); it != truth_first_seen_.end();) {
        if (!live.count(it->first)) {
            it = truth_first_seen_.erase(it);
        } else {
            ++it;
        }
    }
    return result;
}

void CarlaCosimComponent::PublishTrafficLights(double timestamp, uint64_t sequence) {
    if (traffic_light_writer_) {
        traffic_light_writer_->Write(MakeTrafficLights(timestamp, sequence));
    }
}

void CarlaCosimComponent::UpdateSpectator(const carla::client::WorldSnapshot& snapshot) {
    if (!config_.spectator_follow() || !world_.has_value() || !ego_) {
        return;
    }
    const auto ego_snapshot = snapshot.Find(ego_->GetId());
    auto spectator = world_->GetSpectator();
    if (!ego_snapshot.has_value() || !spectator) {
        return;
    }
    const auto& transform = ego_snapshot->transform;
    const auto forward = transform.GetForwardVector();
    carla::geom::Location location(
            transform.location.x - config_.spectator_follow_distance_m() * forward.x,
            transform.location.y - config_.spectator_follow_distance_m() * forward.y,
            transform.location.z - config_.spectator_follow_distance_m() * forward.z
                    + config_.spectator_follow_height_m());
    carla::geom::Rotation rotation;
    rotation.pitch = static_cast<float>(config_.spectator_follow_pitch_deg());
    rotation.yaw = transform.rotation.yaw;
    rotation.roll = 0.0f;
    spectator->SetTransform(carla::geom::Transform(location, rotation));
}

double CarlaCosimComponent::NormalizeAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

void CarlaCosimComponent::WaitForFeedback(double t, bool planning_frame) {
    const bool compass = config_.mode() == "compass";
    const bool autopilot = config_.driver() == CarlaCosimConfig::AUTOPILOT;
    if (autopilot && (!compass || !planning_frame))
        return;
    if (!autopilot
        && ((compass && simulation_elapsed_s_ < config_.startup_hold_s())
            || (!compass && RouteEndConfigured() && !have_planning_command_))) {
        next_pedal_ = HoldBrake();
        return;
    }
    const double eps = config_.timestamp_tolerance_s();
    if (planning_frame && planning_reader_) {
        std::unique_lock<std::mutex> lock(planning_mutex_);
        bool ready = plan_ready_.wait_for(lock, Seconds(config_.planning_timeout_s()), [&] {
            return stop_
                    || (planning_
                        && (compass ? planning_->header().module_name() == config_.tracker().module()
                                            && std::abs(planning_->header().timestamp_sec() - t) < eps
                                    : planning_->header().timestamp_sec() >= t - eps));
        });
        if (stop_)
            return;
        if (ready)
            matched_plan_ = planning_;
        else {
            ++missed_plans_;
            matched_plan_.reset();
        }
    } else if (!compass)
        matched_plan_.reset();
    if (autopilot)
        return;
    if (!control_reader_ || (compass && planning_reader_
        && (!matched_plan_ || matched_plan_->estop().is_estop() || matched_plan_->trajectory_point_size() < 2))) {
        next_pedal_ = HoldBrake();
        return;
    }
    std::unique_lock<std::mutex> lock(control_mutex_);
    const bool ready = feedback_ready_.wait_for(lock, Seconds(config_.control_timeout_s()), [&] {
        if (stop_)
            return true;
        if (!control_)
            return false;
        const auto& debug = control_->debug().input_debug();
        if (!debug.has_localization_header())
            return !compass && control_->header().timestamp_sec() >= t - eps;
        if (std::abs(debug.localization_header().timestamp_sec() - t) > eps)
            return false;
        if (!matched_plan_)
            return true;
        if (!debug.has_trajectory_header())
            return false;
        const double delta = debug.trajectory_header().timestamp_sec() - matched_plan_->header().timestamp_sec();
        return compass ? std::abs(delta) < eps && debug.trajectory_header().module_name() == config_.tracker().module()
                       : delta >= -eps;
    });
    if (stop_)
        return;
    if (ready)
        next_pedal_ = ToPedals(*control_);
    else {
        ++missed_controls_;
        if (compass)
            next_pedal_ = HoldBrake();
    }
}

void CarlaCosimComponent::StopWithError(const std::exception& e) {
    AERROR << "CARLA co-simulation stopped: " << e.what();
    stop_ = true;
    cyber::AsyncShutdown();
}

CarlaCosimComponent::TickSample CarlaCosimComponent::SampleTick(uint64_t previous) {
    const auto frame = world_->Tick(client_->GetTimeout());
    const auto snapshot = world_->GetSnapshot();
    if (snapshot.GetFrame() != frame || frame != previous + 1)
        throw std::runtime_error("another client advanced the CARLA world");
    return {snapshot, SampleFeedback()};
}

void CarlaCosimComponent::BufferTicks(uint64_t previous, uint64_t sequence, double t0) {
    try {
        while (!stop_) {
            std::unique_lock<std::mutex> lock(tick_mutex_);
            tick_ready_.wait(lock, [&] { return stop_ || tick_buffer_.size() < config_.state_buffer_ticks(); });
            if (stop_)
                break;
            lock.unlock();
            auto sample = SampleTick(previous);
            previous = sample.snapshot.GetFrame();
            if (++sequence % std::max(1L, std::lround(config_.spectator_period_s() / config_.fixed_delta_s())) == 0)
                UpdateSpectator(sample.snapshot);
            const bool final = config_.max_sim_s() > 0
                    && sample.snapshot.GetTimestamp().elapsed_seconds - t0 >= config_.max_sim_s();
            lock.lock();
            tick_buffer_.push_back(std::move(sample));
            tick_ready_.notify_all();
            if (final)
                break;
        }
    } catch (const std::exception& e) {
        StopWithError(e);
    }
    std::lock_guard<std::mutex> lock(tick_mutex_);
    ticker_done_ = true;
    tick_ready_.notify_all();
}

std::optional<CarlaCosimComponent::TickSample> CarlaCosimComponent::TakeTick(bool prefill) {
    std::unique_lock<std::mutex> lock(tick_mutex_);
    tick_ready_.wait(lock, [&] {
        return stop_ || ticker_done_ || tick_buffer_.size() >= (prefill ? config_.state_buffer_ticks() : 1);
    });
    if (stop_ || tick_buffer_.empty())
        return std::nullopt;
    auto sample = std::move(tick_buffer_.front());
    tick_buffer_.pop_front();
    tick_ready_.notify_all();
    return sample;
}

void CarlaCosimComponent::Run() {
    try {
        const auto start = Steady::now();
        const auto initial = world_->GetSnapshot();
        const double t0 = initial.GetTimestamp().elapsed_seconds;
        auto previous = initial.GetFrame();
        const auto dt = config_.fixed_delta_s();
        const auto ticks = [dt](double period) { return std::max<int64_t>(1, std::llround(period / dt)); };
        const auto planning_ticks = ticks(config_.planning_period_s());
        const auto truth_ticks
                = ticks(config_.has_truth_period_s() ? config_.truth_period_s() : config_.camera_period_s());
        const bool buffered
                = Lockstep() && config_.mode() == "sensor" && config_.driver() == CarlaCosimConfig::AUTOPILOT;
        bool prefill = true;
        auto next_state = start;
        if (buffered)
            ticker_ = std::thread(&CarlaCosimComponent::BufferTicks, this, previous, sequence_, t0);
        while (!stop_ && !cyber::IsShutdown()) {
            PaceRenderer(previous);
            ApplyControl();
            auto sample = buffered ? TakeTick(prefill) : std::optional<TickSample>(SampleTick(previous));
            if (!sample)
                break;
            const auto& snapshot = sample->snapshot;
            const auto frame = previous = snapshot.GetFrame();
            ++sequence_;
            simulation_elapsed_s_ = snapshot.GetTimestamp().elapsed_seconds - t0;
            if (buffered) {
                if (prefill || Steady::now() > next_state + Seconds(dt))
                    next_state = Steady::now();
                prefill = false;
                next_state += Seconds(dt);
                std::this_thread::sleep_until(next_state - Seconds(config_.clock_settle_s()));
            } else if (!Lockstep())
                std::this_thread::sleep_until(start + Seconds(simulation_elapsed_s_));
            const double timestamp = Lockstep() ? config_.time_base_s() + simulation_elapsed_s_ : WallTime();
            current_timestamp_ = timestamp;
            if (clock_writer_) {
                PublishClock(timestamp);
                std::this_thread::sleep_for(Seconds(config_.clock_settle_s()));
            }
            CaptureState capture;
            TransformStampeds tf;
            PublishState(
                    snapshot,
                    timestamp,
                    sequence_,
                    sample->feedback,
                    &capture.ego,
                    &capture.chassis,
                    &capture.localization,
                    &tf);
            if (!buffered && sequence_ % ticks(config_.spectator_period_s()) == 0)
                UpdateSpectator(snapshot);
            {
                std::lock_guard<std::mutex> lock(states_mutex_);
                states_.emplace(frame, capture);
                while (states_.size() > config_.state_history_ticks())
                    states_.erase(states_.begin());
            }
            if (raw_lidar_queue_)
                raw_lidar_queue_->Advance(frame);
            if (semantic_lidar_queue_)
                semantic_lidar_queue_->Advance(frame);
            bool planning_frame = config_.mode() != "sensor" && sequence_ % planning_ticks == 0;
            if (sequence_ % planning_ticks == 0) {
                if (perception_writer_)
                    perception_writer_->Write(MakeTruthObstacles(
                            snapshot,
                            capture.ego,
                            timestamp,
                            sequence_,
                            Lockstep() ? "perception_obstacle" : "carla_ground_truth"));
                if ((compass_writer_ || traversable_writer_) && config_.compass_route_surface())
                    PublishRouteSurface(capture, snapshot);
                else if (traffic_light_writer_ && !semantic_lidar_sensor_)
                    PublishTrafficLights(timestamp, sequence_);
            }
            if (truth_writer_ && (cameras_.empty() || config_.has_truth_period_s()) && sequence_ % truth_ticks == 0)
                truth_writer_->Write(
                        MakeTruthObstacles(snapshot, capture.ego, timestamp, sequence_, "carla_ground_truth"));
            if ((!cameras_.empty() || chase_) && PublishCameras(frame, snapshot, capture))
                planning_frame = true;
            if (RouteEndConfigured() && simulation_elapsed_s_ >= config_.startup_hold_s())
                StartRouteRequester();
            if (Lockstep())
                WaitForFeedback(timestamp, planning_frame);
            const bool compass = config_.mode() == "compass";
            const auto& goal = compass ? route_goal_ : routing_goal_;
            const bool engaged = compass ? has_route_goal_ && simulation_elapsed_s_ >= config_.startup_hold_s()
                                         : RouteEndConfigured() && have_planning_command_;
            if ((config_.stop_at_goal() && engaged && std::abs(capture.ego.speed) < config_.goal_speed_mps()
                 && Distance2d(capture.ego.x, capture.ego.y, goal.x, goal.y) < config_.goal_radius_m())
                || (config_.max_sim_s() > 0 && simulation_elapsed_s_ >= config_.max_sim_s())) {
                if (camera_worker_.joinable()) {
                    std::unique_lock<std::mutex> lock(camera_publish_mutex_);
                    camera_publish_condition_.wait_for(
                            lock, Seconds(config_.camera_wait_timeout_s() + config_.camera_playout_delay_s()), [&] {
                                return stop_ || (camera_publish_queue_.empty() && !camera_publishing_);
                            });
                }
                cyber::AsyncShutdown();
                break;
            }
        }
        const auto groups = camera_groups_.load();
        const auto camera_samples = groups * cameras_.size();
        const auto per_group_ms = [groups](uint64_t value) {
            return groups ? static_cast<double>(value) / groups / 1.0e6 : 0.0;
        };
        const auto per_camera_ms = [camera_samples](uint64_t value) {
            return camera_samples ? static_cast<double>(value) / camera_samples / 1.0e6 : 0.0;
        };
        AINFO << "Finished ticks=" << sequence_ << " camera_groups=" << groups
              << " camera_misses=" << camera_drops_.load() << " missing_images=" << missing_images_
              << " late_groups=" << late_images_ << " full_queue=" << queue_drops_
              << " camera_capture_ms=" << per_camera_ms(camera_capture_ns_.load())
              << " camera_convert_ms=" << per_camera_ms(camera_convert_ns_.load())
              << " camera_write_ms=" << per_group_ms(camera_write_ns_.load())
              << " truth_drops=" << truth_drops_.load() << " planning_timeouts=" << missed_plans_.load()
              << " control_timeouts=" << missed_controls_.load() << " collisions=" << collisions_->load();
    } catch (const std::exception& e) {
        StopWithError(e);
    }
}

void CarlaCosimComponent::Clear() {
    {
        std::scoped_lock lock(control_mutex_, planning_mutex_);
        stop_ = true;
    }
    feedback_ready_.notify_all();
    plan_ready_.notify_all();
    {
        std::scoped_lock lock(camera_publish_mutex_, chase_mutex_, truth_mutex_);
        camera_stop_ = true;
    }
    camera_publish_condition_.notify_all();
    chase_ready_.notify_all();
    truth_ready_.notify_all();
    {
        std::lock_guard<std::mutex> lock(tick_mutex_);
        tick_ready_.notify_all();
    }
    if (raw_lidar_queue_)
        raw_lidar_queue_->Close();
    if (semantic_lidar_queue_)
        semantic_lidar_queue_->Close();
    for (auto& camera : cameras_)
        camera.queue->Close();
    if (worker_.joinable())
        worker_.join();
    if (ticker_.joinable())
        ticker_.join();
    if (raw_worker_.joinable())
        raw_worker_.join();
    if (semantic_worker_.joinable())
        semantic_worker_.join();
    if (route_worker_.joinable())
        route_worker_.join();
    if (camera_worker_.joinable())
        camera_worker_.join();
    if (truth_worker_.joinable())
        truth_worker_.join();
    if (chase_worker_.joinable())
        chase_worker_.join();
    image_pool_.reset();
    auto cleanup = [](auto action) {
        try {
            action();
        } catch (const std::exception& error) {
            AWARN << "CARLA cleanup: " << error.what();
        }
    };
    for (auto& camera : cameras_)
        cleanup([&] { camera.sensor->Stop(); });
    if (chase_)
        cleanup([&] { chase_->sensor->Stop(); });
    if (collision_)
        cleanup([&] { collision_->Stop(); });
    if (raw_lidar_sensor_)
        cleanup([&] { raw_lidar_sensor_->Stop(); });
    if (semantic_lidar_sensor_)
        cleanup([&] { semantic_lidar_sensor_->Stop(); });
    for (auto& walker : walker_controllers_)
        cleanup([&] { walker->Stop(); });
    walker_controllers_.clear();
    for (auto it = owned_actors_.rbegin(); it != owned_actors_.rend(); ++it) {
        cleanup([&] {
            if ((*it)->IsAlive())
                (*it)->Destroy();
        });
    }
    owned_actors_.clear();
    cameras_.clear();
    chase_.reset();
    collision_.reset();
    raw_lidar_sensor_.reset();
    semantic_lidar_sensor_.reset();
    ego_.reset();
    if (tm_sync_)
        cleanup([&] { client_->GetInstanceTM(config_.traffic_manager_port()).SetSynchronousMode(false); });
    if (world_ && original_settings_) {
        cleanup([&] {
            auto settings = *original_settings_;
            if (config_.restore_async_on_exit()) {
                settings.synchronous_mode = false;
                settings.fixed_delta_seconds.reset();
            }
            world_->ApplySettings(settings, client_->GetTimeout());
        });
    }
    if (world_ && original_weather_ && config_.restore_weather_on_exit())
        cleanup([&] { world_->SetWeather(*original_weather_); });
    original_settings_.reset();
    original_weather_.reset();
    world_.reset();
    client_.reset();
}

CYBER_REGISTER_COMPONENT(CarlaCosimComponent)

}  // namespace carla_cosim
}  // namespace apollo
