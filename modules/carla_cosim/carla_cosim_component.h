#pragma once

#include <atomic>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "cyber/base/thread_pool.h"
#include "carla/client/Client.h"
#include "carla/client/Map.h"
#include "carla/client/Sensor.h"
#include "carla/client/TrafficLight.h"
#include "carla/client/Vehicle.h"
#include "carla/client/WalkerAIController.h"
#include "carla/client/World.h"
#include "carla/client/WorldSnapshot.h"
#include "carla/geom/Transform.h"
#include "carla/rpc/ObjectLabel.h"
#include "carla/sensor/data/Image.h"
#include "carla/sensor/data/LidarMeasurement.h"
#include "carla/sensor/data/SemanticLidarMeasurement.h"

#include "cyber/component/component.h"
#include "cyber/service/client.h"
#include "modules/common_msgs/basic_msgs/geometry.pb.h"
#include "modules/common_msgs/chassis_msgs/chassis.pb.h"
#include "modules/common_msgs/control_msgs/control_cmd.pb.h"
#include "modules/common_msgs/external_command_msgs/command_status.pb.h"
#include "modules/common_msgs/external_command_msgs/lane_follow_command.pb.h"
#include "modules/common_msgs/localization_msgs/localization.pb.h"
#include "modules/common_msgs/perception_msgs/perception_obstacle.pb.h"
#include "modules/common_msgs/perception_msgs/traffic_light_detection.pb.h"
#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/common_msgs/planning_msgs/planning_command.pb.h"
#include "modules/common_msgs/routing_msgs/routing.pb.h"
#include "modules/common_msgs/sensor_msgs/pointcloud.pb.h"
#include "modules/common_msgs/sensor_msgs/sensor_image.pb.h"
#include "modules/common_msgs/transform_msgs/transform.pb.h"
#include "cyber/proto/clock.pb.h"

#include "modules/carla_cosim/carla_cosim_config.pb.h"
#include "modules/carla_cosim/carla_planning_frame.pb.h"

namespace apollo {
namespace carla_cosim {

class CarlaCosimComponent final : public cyber::Component<> {
public:
    CarlaCosimComponent() = default;
    ~CarlaCosimComponent() override = default;

    bool Init() override;

private:
    struct ImageFrame {
        uint64_t frame = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        carla::SharedPtr<carla::sensor::data::Image> pixels;
    };

    struct LidarFrame {
        uint64_t frame = 0;
        double timestamp = 0.0;
        carla::geom::Transform transform;
        std::vector<carla::sensor::data::LidarDetection> points;
    };

    struct SemanticLidarFrame {
        uint64_t frame = 0;
        double timestamp = 0.0;
        carla::geom::Transform transform;
        std::vector<carla::sensor::data::SemanticLidarDetection> points;
    };

    template <typename T>
    class FrameQueue {
    public:
        explicit FrameQueue(size_t limit) : limit_(limit) {}
        void Put(T value);
        void Close();
        void Advance(uint64_t frame);
        std::optional<uint64_t> NextFrame();
        std::optional<T> WaitThrough();
        std::optional<T> Take(uint64_t frame, std::chrono::steady_clock::time_point deadline);
        std::optional<T> PopThrough(uint64_t frame);

    private:
        std::condition_variable ready_;
        bool closed_ = false;
        uint64_t through_ = 0;
        std::mutex mutex_;
        std::deque<T> frames_;
        size_t limit_;
    };

    struct CameraRuntime {
        CameraConfig config;
        carla::SharedPtr<carla::client::Sensor> sensor;
        std::shared_ptr<FrameQueue<ImageFrame>> queue;
    };

    struct CameraPublishJob {
        uint64_t frame, sequence;
        double stamp;
        std::chrono::steady_clock::time_point deadline, publish_at;
        std::shared_ptr<perception::PerceptionObstacles> truth;
    };
    struct ChaseJob {
        ImageFrame image;
        double stamp;
        uint64_t sequence;
    };

    struct RoutePoint {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double s = 0.0;
        double heading = 0.0;
        double lane_width = 0.0;
    };

    struct VehicleGeometry {
        double rear_axle_x = 0.0;
        double front_axle_x = 0.0;
        double wheel_base = 0.0;
        double wheel_radius = 0.0;
        double length = 0.0;
        double width = 0.0;
        double height = 0.0;
        double bbox_center_x = 0.0;
        double track_width = 0.0;
    };

    struct TruthActorInfo {
        perception::PerceptionObstacle::Type type = perception::PerceptionObstacle::UNKNOWN;
        perception::PerceptionObstacle::SubType sub_type = perception::PerceptionObstacle::ST_UNKNOWN;
        carla::geom::Location bbox_center;
        carla::geom::Vector3D bbox_extent;
    };

    struct TrackState {
        double timestamp = 0.0;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double first_seen = 0.0;
        std::array<double, 3> velocity{};
    };

    struct EgoState {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double heading = 0.0;
        double speed = 0.0;
        carla::geom::Transform actor_transform;
        carla::geom::Vector3D velocity;
        carla::geom::Vector3D acceleration;
        carla::geom::Vector3D angular_velocity;
        std::array<double, 9> world_from_flu{};
    };

    struct CaptureState {
        EgoState ego;
        localization::LocalizationEstimate localization;
        canbus::Chassis chassis;
    };

    struct Feedback {
        carla::rpc::VehicleControl pedals;
        double steering_pct;
    };
    struct TickSample {
        carla::client::WorldSnapshot snapshot;
        Feedback feedback;
    };
    Feedback SampleFeedback() const;
    TickSample SampleTick(uint64_t previous);
    void BufferTicks(uint64_t previous, uint64_t sequence, double t0);
    std::optional<TickSample> TakeTick(bool prefill);
    std::optional<CaptureState> LidarState(uint64_t frame, double period);
    void LidarLoop(bool semantic);
    bool InitializeBridge();
    bool LoadConfig();
    bool ConnectCarla();
    bool ConfigureWorld();
    bool SpawnActors();
    void SpawnWalkers();
    bool SpawnCameras();
    bool SpawnLidars();
    bool MeasureVehicleGeometry();
    bool MeasureMaxSteer();
    bool LoadTrafficLightMap();
    bool BuildRoute();
    bool BuildRouteToGoal(
            const carla::SharedPtr<carla::client::Waypoint>& start,
            const carla::SharedPtr<carla::client::Waypoint>& goal,
            std::vector<carla::SharedPtr<carla::client::Waypoint>>* path);
    void StartRouteRequester();
    void RouteRequester();
    void Run();
    void Clear() override;

    void OnControl(const std::shared_ptr<control::ControlCommand>& message);
    void OnPlanning(const std::shared_ptr<planning::ADCTrajectory>& message);
    void OnPlanningCommand(const std::shared_ptr<planning::PlanningCommand>& message);

    static void OnCamera(
            const std::shared_ptr<FrameQueue<ImageFrame>>& queue,
            const carla::SharedPtr<carla::sensor::SensorData>& data);
    static void OnRawLidar(
            const std::shared_ptr<FrameQueue<LidarFrame>>& queue,
            const carla::SharedPtr<carla::sensor::SensorData>& data);
    static void OnSemanticLidar(
            const std::shared_ptr<FrameQueue<SemanticLidarFrame>>& queue,
            const carla::SharedPtr<carla::sensor::SensorData>& data);
    void ApplyControl();
    bool TrackPlanning(const planning::ADCTrajectory& plan, double now, carla::rpc::VehicleControl* pedal);
    void PublishClock(double timestamp);
    void PublishState(
            const carla::client::WorldSnapshot& snapshot,
            double timestamp,
            uint64_t sequence,
            const Feedback& feedback,
            EgoState* state,
            canbus::Chassis* chassis,
            localization::LocalizationEstimate* localization,
            transform::TransformStampeds* tf);
    void FindCameraPhase();
    bool PublishCameras(uint64_t frame, const carla::client::WorldSnapshot& snapshot, const CaptureState& state);
    bool PublishGroup(const CameraPublishJob& job);
    void ResyncCameras(uint64_t missed);
    void PaceRenderer(uint64_t frame);
    void TruthLoop();
    struct TruthJob {
        carla::client::WorldSnapshot snapshot;
        EgoState ego;
        double stamp;
        uint64_t sequence;
    };
    std::thread truth_worker_;
    std::mutex truth_mutex_, truth_cache_mutex_;
    std::condition_variable truth_ready_;
    std::deque<TruthJob> truth_jobs_;
    std::atomic<uint64_t> truth_drops_{0};
    void ChaseLoop();
    void StopWithError(const std::exception& error);
    void WaitForFeedback(double timestamp, bool planning_frame);
    bool Lockstep() const {
        return config_.execution() == CarlaCosimConfig::LOCKSTEP;
    }
    void PublishRouteSurface(const CaptureState& capture, const carla::client::WorldSnapshot& snapshot);
    void EmitCompass(
            const CaptureState& state,
            const drivers::PointCloud& surface,
            const perception::PerceptionObstacles& obstacles,
            const perception::TrafficLightDetection* lights,
            double distance);
    RoutePoint InterpolateRoute(double station) const;
    bool SetRoutingGoal();
    void PublishCompass(const SemanticLidarFrame& lidar, const CaptureState& capture);
    void PublishTrafficLights(double timestamp, uint64_t sequence);
    void UpdateSpectator(const carla::client::WorldSnapshot& snapshot);
    void CameraPublisherLoop();

    std::shared_ptr<drivers::Image> MakeImage(
            const CameraConfig& camera,
            const ImageFrame& frame,
            double timestamp,
            uint64_t sequence,
            unsigned scale = 1,
            unsigned downsample = 1) const;
    std::shared_ptr<drivers::PointCloud> MakeRawCloud(const LidarFrame& frame, double timestamp, uint64_t sequence)
            const;
    std::shared_ptr<perception::PerceptionObstacles> MakeTruthObstacles(
            const carla::client::WorldSnapshot& snapshot,
            const EgoState& ego,
            double timestamp,
            uint64_t sequence,
            const std::string& module);
    std::shared_ptr<perception::TrafficLightDetection> MakeTrafficLights(double timestamp, uint64_t sequence) const;
    std::shared_ptr<perception::PerceptionObstacles> DecodeSemanticObstacles(
            const SemanticLidarFrame& frame,
            double timestamp,
            uint64_t sequence);
    std::shared_ptr<drivers::PointCloud> DecodeRoadCloud(
            const SemanticLidarFrame& frame,
            double timestamp,
            uint64_t sequence);

    EgoState MakeEgoState(const carla::client::WorldSnapshot& snapshot) const;
    static double NormalizeAngle(double angle);
    static std::array<double, 9> BodyRotation(const carla::geom::Transform& transform);
    static std::array<double, 4> Quaternion(const std::array<double, 9>& rotation);
    static std::pair<perception::PerceptionObstacle::Type, perception::PerceptionObstacle::SubType> ClassifyActor(
            const std::string& type_id,
            int number_of_wheels);
    static void SetPoint(apollo::common::Point3D* point, double x, double y, double z);
    static void SetPoint(apollo::common::PointENU* point, double x, double y, double z);
    static void SetHeader(
            apollo::common::Header* header,
            const std::string& module,
            double timestamp,
            uint64_t sequence);
    double RouteProgress(double x, double y);
    std::vector<std::pair<double, double>> RoutePreview() const;
    double RouteRemaining(double x, double y);
    bool RouteEndConfigured() const;

    CarlaCosimConfig config_;
    std::unique_ptr<carla::client::Client> client_;
    std::optional<carla::client::World> world_;
    carla::SharedPtr<carla::client::Vehicle> ego_;
    std::vector<carla::SharedPtr<carla::client::Actor>> owned_actors_;
    std::vector<carla::SharedPtr<carla::client::WalkerAIController>> walker_controllers_;
    std::vector<CameraRuntime> cameras_;
    carla::SharedPtr<carla::client::Sensor> raw_lidar_sensor_;
    carla::SharedPtr<carla::client::Sensor> semantic_lidar_sensor_;
    std::shared_ptr<FrameQueue<LidarFrame>> raw_lidar_queue_;
    std::shared_ptr<FrameQueue<SemanticLidarFrame>> semantic_lidar_queue_;

    std::optional<carla::rpc::EpisodeSettings> original_settings_;
    std::optional<carla::rpc::WeatherParameters> original_weather_;
    bool tm_sync_ = false;
    carla::geom::Location raw_mount_;
    VehicleGeometry geometry_;
    double measured_max_steer_deg_ = 0.0;
    std::map<uint64_t, CaptureState> states_;
    std::mutex states_mutex_;
    std::thread raw_worker_, semantic_worker_, ticker_;
    std::mutex tick_mutex_;
    std::condition_variable tick_ready_;
    std::deque<TickSample> tick_buffer_;
    bool ticker_done_ = false;
    std::atomic<uint64_t> camera_phase_{0};
    std::optional<CameraRuntime> chase_;
    std::thread chase_worker_;
    std::mutex chase_mutex_;
    std::condition_variable chase_ready_;
    std::optional<ChaseJob> chase_job_;
    carla::SharedPtr<carla::client::Sensor> collision_;
    std::shared_ptr<std::atomic<uint64_t>> collisions_ = std::make_shared<std::atomic<uint64_t>>(0);
    std::atomic<uint64_t> camera_drops_{0}, camera_groups_{0};
    std::atomic<uint64_t> missing_images_{0}, late_images_{0}, queue_drops_{0};
    std::atomic<uint64_t> camera_capture_ns_{0}, camera_convert_ns_{0}, camera_write_ns_{0};
    std::unique_ptr<cyber::base::ThreadPool> image_pool_;
    uint64_t camera_period_ticks_ = 1;
    bool tracking_ = false;
    bool reached_goal_ = false;
    std::mutex navigation_mutex_;
    double navigation_stamp_ = 0.0;
    std::atomic<double> current_timestamp_{0.0};
    double simulation_elapsed_s_ = 0.0;
    double remaining_m_ = 0.0;
    std::vector<RoutePoint> route_;
    double route_progress_s_ = 0.0;
    double route_goal_s_ = 0.0;
    RoutePoint route_goal_, routing_goal_;
    std::vector<std::pair<double, drivers::PointXYZIT>> surface_points_;
    std::atomic<bool> have_planning_command_{false};
    carla::rpc::VehicleControl next_pedal_;
    std::optional<planning::ADCTrajectory> matched_plan_;
    std::condition_variable feedback_ready_, plan_ready_;
    std::atomic<uint64_t> missed_controls_{0}, missed_plans_{0};
    bool has_route_goal_ = false;
    bool route_request_started_ = false;
    std::thread route_worker_;
    struct GroundHit {
        std::array<double, 3> xyz;
        uint64_t stamp, order;
        double sim_time;
    };
    std::map<std::pair<int, int>, GroundHit> ground_;
    uint64_t ground_order_ = 0;
    std::unordered_map<uint32_t, TrackState> semantic_tracks_;
    std::unordered_map<uint32_t, TruthActorInfo> truth_static_;
    std::unordered_map<uint32_t, double> truth_first_seen_;
    std::vector<std::pair<std::string, carla::SharedPtr<carla::client::TrafficLight>>> traffic_lights_;

    std::shared_ptr<cyber::Writer<cyber::proto::Clock>> clock_writer_;
    std::shared_ptr<cyber::Writer<localization::LocalizationEstimate>> localization_writer_;
    std::shared_ptr<cyber::Writer<canbus::Chassis>> chassis_writer_;
    std::shared_ptr<cyber::Writer<transform::TransformStampeds>> tf_writer_;
    std::map<std::string, std::shared_ptr<cyber::Writer<drivers::Image>>> camera_writers_;
    std::shared_ptr<cyber::Writer<drivers::PointCloud>> raw_lidar_writer_;
    std::shared_ptr<cyber::Writer<drivers::PointCloud>> traversable_writer_;
    std::shared_ptr<cyber::Writer<executor::CarlaPlanningFrame>> compass_writer_;
    std::shared_ptr<cyber::Writer<perception::PerceptionObstacles>> truth_writer_;
    std::shared_ptr<cyber::Writer<perception::PerceptionObstacles>> perception_writer_;
    std::shared_ptr<cyber::Writer<perception::TrafficLightDetection>> traffic_light_writer_;
    std::shared_ptr<cyber::Writer<routing::RoutingResponse>> routing_writer_;
    std::shared_ptr<cyber::Client<external_command::LaneFollowCommand, external_command::CommandStatus>>
            lane_follow_client_;

    std::shared_ptr<cyber::Reader<control::ControlCommand>> control_reader_;
    std::shared_ptr<cyber::Reader<planning::ADCTrajectory>> planning_reader_;
    std::shared_ptr<cyber::Reader<planning::PlanningCommand>> planning_command_reader_;

    mutable std::mutex control_mutex_;
    std::optional<control::ControlCommand> control_;
    mutable std::mutex planning_mutex_;
    std::optional<planning::ADCTrajectory> planning_;

    std::atomic<bool> stop_{false};
    std::thread worker_;
    std::atomic<bool> camera_stop_{false};
    std::thread camera_worker_;
    std::mutex camera_publish_mutex_;
    std::condition_variable camera_publish_condition_;
    std::deque<CameraPublishJob> camera_publish_queue_;
    bool camera_publishing_ = false;
    uint64_t active_capture_ = 0;
    std::chrono::steady_clock::time_point active_deadline_;
    uint64_t sequence_ = 0;
};

}  // namespace carla_cosim
}  // namespace apollo
