#include "modules/carla_cosim/runtime_config.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

#include "cyber/common/file.h"

namespace apollo::carla_cosim {
namespace {
namespace fs = std::filesystem;
void Require(bool condition, const std::string& field) {
    if (!condition)
        throw std::invalid_argument("invalid co-simulation configuration: " + field);
}
fs::path ReferencedFile(const fs::path& owner, const std::string& name) {
    auto path = owner.parent_path() / name;
    if (fs::is_regular_file(path))
        return fs::canonical(path);
    std::string found;
    Require(!name.empty() && cyber::common::GetFilePathWithEnv(name, "APOLLO_CONF_PATH", &found)
                    && fs::is_regular_file(found),
            "cannot locate " + name + " from " + owner.string());
    return fs::canonical(found);
}
void CheckFinite(const google::protobuf::Message& message) {
    const auto* reflection = message.GetReflection();
    for (int i = 0; i < message.GetDescriptor()->field_count(); ++i) {
        const auto* f = message.GetDescriptor()->field(i);
        using F = google::protobuf::FieldDescriptor;
        if (f->cpp_type() == F::CPPTYPE_DOUBLE) {
            Require(std::isfinite(reflection->GetDouble(message, f)), f->full_name());
        } else if (f->cpp_type() == F::CPPTYPE_MESSAGE) {
            if (f->is_repeated()) {
                for (int j = 0; j < reflection->FieldSize(message, f); ++j)
                    CheckFinite(reflection->GetRepeatedMessage(message, f, j));
            } else if (reflection->HasField(message, f)) {
                CheckFinite(reflection->GetMessage(message, f));
            }
        }
    }
}
void ResolveLidar(LidarConfig* l, double period, unsigned points_per_ring) {
    if (!l->has_sensor_tick_s())
        l->set_sensor_tick_s(period);
    Require(l->sensor_tick_s() > 0 && l->channels() && l->range_m() > 0, "lidar timing, channels and range");
    if (!l->has_rotation_frequency_hz())
        l->set_rotation_frequency_hz(1. / l->sensor_tick_s());
    if (!l->has_points_per_second()) {
        double rate = std::round(l->channels() * double(points_per_ring) / l->sensor_tick_s());
        Require(rate > 0 && rate <= std::numeric_limits<uint32_t>::max(), "lidar points_per_second");
        l->set_points_per_second(static_cast<uint32_t>(rate));
    }
    Require(l->rotation_frequency_hz() > 0 && l->points_per_second() && !l->role_name().empty()
                    && l->lower_fov_deg() < l->upper_fov_deg() && l->horizontal_fov_deg() > 0
                    && l->horizontal_fov_deg() <= 360,
            "lidar blueprint");
}
}  // namespace
void LoadProfileFiles(const std::string& path, CarlaCosimConfig* c) {
    auto owner = fs::canonical(path);
    auto rig_owner = owner;
    std::set<fs::path> visited{owner};
    while (c->has_base_config_file()) {
        owner = ReferencedFile(owner, c->base_config_file());
        Require(visited.insert(owner).second, "base_config_file cycle at " + owner.string());
        CarlaCosimConfig base;
        Require(cyber::common::GetProtoFromFile(owner.string(), &base), "invalid base " + owner.string());
        if (!c->has_rig_file() && base.has_rig_file())
            rig_owner = owner;
        // Replace explicit lists as a whole. MergeFrom alone would append duplicate cameras/missions.
        if (c->cameras_size())
            base.clear_cameras();
        if (c->missions_size())
            base.clear_missions();
        if (c->enabled_cameras_size())
            base.clear_enabled_cameras();
        c->clear_base_config_file();
        base.MergeFrom(*c);
        c->Swap(&base);
    }
    if (!c->rig_file().empty()) {
        auto rig_path = ReferencedFile(rig_owner, c->rig_file());
        CameraRigConfig rig;
        Require(cyber::common::GetProtoFromFile(rig_path.string(), &rig), "invalid camera rig " + rig_path.string());
        if (!c->has_rig_origin_height_m() && rig.has_origin_height_m())
            c->set_rig_origin_height_m(rig.origin_height_m());
        if (!c->cameras_size())
            c->mutable_cameras()->Swap(rig.mutable_cameras());
    }
}

void ResolveConfig(CarlaCosimConfig* c) {
    CheckFinite(*c);
    const bool sensor = c->mode() == "sensor", compass = c->mode() == "compass";
    const bool obstacle = c->mode() == "obstacle" || c->mode() == "truth";
    Require(sensor || compass || obstacle, "mode");
    if (!c->has_execution())
        c->set_execution(sensor ? CarlaCosimConfig::STREAM : CarlaCosimConfig::LOCKSTEP);
    const bool lockstep = c->execution() == CarlaCosimConfig::LOCKSTEP;
    Require(!compass || lockstep, "compass mode requires LOCKSTEP; select sensor for streaming Compass lidar");
    if (!c->has_driver())
        c->set_driver(lockstep && !compass ? CarlaCosimConfig::AUTOPILOT : CarlaCosimConfig::APOLLO);
    const bool apollo = c->driver() == CarlaCosimConfig::APOLLO;
    if (!c->has_publish_cameras())
        c->set_publish_cameras(sensor);
    if (!c->has_publish_chase_camera())
        c->set_publish_chase_camera(sensor && !lockstep && c->publish_cameras());
    if (!c->has_publish_raw_lidar())
        c->set_publish_raw_lidar(sensor && !lockstep);
    if (!c->has_publish_compass())
        c->set_publish_compass(compass || (sensor && apollo && !lockstep));
    if (!c->has_publish_truth())
        c->set_publish_truth(sensor && !c->truth_channel().empty());
    if (!c->has_publish_perception())
        c->set_publish_perception(obstacle);
    if (!c->has_publish_traffic_lights())
        c->set_publish_traffic_lights(!sensor);
    if (!c->has_relay_planning_command())
        c->set_relay_planning_command(sensor && (lockstep || apollo));
    if (!c->has_compass_route_surface())
        c->set_compass_route_surface(compass);
    if (!c->has_publish_traversable_cloud())
        c->set_publish_traversable_cloud(c->publish_compass() && !c->compass_route_surface());
    const bool surface = c->publish_compass() || c->publish_traversable_cloud();
    if (!c->has_request_routing())
        c->set_request_routing(lockstep && !compass && apollo && c->route_enabled());
    if (!c->has_publish_clock())
        c->set_publish_clock(lockstep);
    if (!c->has_subscribe_planning())
        c->set_subscribe_planning(lockstep || c->publish_compass());
    if (!c->has_collision_sensor())
        c->set_collision_sensor(lockstep);
    if (!c->has_apply_weather())
        c->set_apply_weather(lockstep || !sensor);
    if (!c->has_measure_max_steer())
        c->set_measure_max_steer(lockstep);
    if (!c->has_sticky_control())
        c->set_sticky_control(!lockstep && c->publish_compass() && apollo);
    if (!c->has_restore_weather_on_exit())
        c->set_restore_weather_on_exit(compass);
    if (!c->has_stop_at_goal())
        c->set_stop_at_goal(lockstep && apollo);
    if (!c->has_goal_radius_m())
        c->set_goal_radius_m(compass ? 2. : 3.);
    if (!c->has_routing_timeout_s())
        c->set_routing_timeout_s(std::max(30., 10. * c->control_timeout_s()));
    if (!c->has_camera_wait_timeout_s())
        c->set_camera_wait_timeout_s(lockstep ? c->planning_timeout_s() : 2 * c->camera_period_s());
    if (!c->has_camera_job_limit())
        c->set_camera_job_limit(lockstep ? 4 : 2);
    if (!c->has_spectator_period_s())
        c->set_spectator_period_s(lockstep && !apollo && sensor ? .1 : c->fixed_delta_s());
    if (!c->has_ego_blueprint() && !sensor)
        c->set_ego_blueprint("vehicle.lincoln.mkz");
    if (compass) {
        if (!c->has_spawn_index())
            c->set_spawn_index(10);
        if (!c->has_route_distance_m())
            c->set_route_distance_m(60.);
        if (!c->has_route_target_speed_mps())
            c->set_route_target_speed_mps(3.);
        if (!c->has_traffic_vehicles())
            c->set_traffic_vehicles(0);
        if (!c->has_traffic_walkers())
            c->set_traffic_walkers(0);
    }
    if (!c->mission().empty()) {
        const auto selected = std::find_if(
                c->missions().begin(), c->missions().end(), [&](const auto& m) { return m.name() == c->mission(); });
        Require(selected != c->missions().end() && sensor && apollo && !lockstep && c->publish_compass()
                        && c->route_enabled(),
                "junction mission requires STREAM/sensor/APOLLO with Compass");
        const auto& m = *selected;
        c->set_town(m.town());
        if (!c->has_use_explicit_spawn())
            c->set_use_explicit_spawn(true);
        if (!c->has_spawn_x())
            c->set_spawn_x(m.spawn_x());
        if (!c->has_spawn_y())
            c->set_spawn_y(m.spawn_y());
        if (!c->has_spawn_z())
            c->set_spawn_z(m.spawn_z());
        if (!c->has_spawn_yaw())
            c->set_spawn_yaw(m.spawn_yaw());
        if (!c->has_route_end_enabled())
            c->set_route_end_enabled(true);
        if (!c->has_route_end_x_m())
            c->set_route_end_x_m(m.goal_x_enu());
        if (!c->has_route_end_y_m())
            c->set_route_end_y_m(m.goal_y_enu());
        if (!c->has_route_target_speed_mps())
            c->set_route_target_speed_mps(m.speed_mps());
    }
    Require(!(surface && c->compass_route_surface()) || c->route_enabled(),
            "map surface requires a route");
    Require(c->routing_response_timeout_s() > 0, "routing_response_timeout_s");
    Require(!c->has_lidar_history_ticks() || c->lidar_history_ticks() > 0, "lidar_history_ticks");
    Require(!c->host().empty() && c->port() && c->port() <= 65535 && c->traffic_manager_port()
                    && c->traffic_manager_port() <= 65535 && c->timeout_s() > 0,
            "RPC/TM endpoint");
    const double dt = c->fixed_delta_s();
    Require(dt > 0 && dt <= .1 && c->substep_delta_s() > 0 && c->max_substeps()
                    && dt <= c->substep_delta_s() * c->max_substeps() + 1e-9,
            "physics timestep/substeps");
    auto period = [dt](double value) {
        double n = value / dt;
        return n >= 1 && std::abs(n - std::round(n)) <= 1e-6;
    };
    Require(period(c->planning_period_s()) && period(c->camera_period_s())
                    && (!c->has_truth_period_s() || period(c->truth_period_s())),
            "period must be a whole number of ticks");
    Require(c->state_history_ticks() && c->state_buffer_ticks() && c->lidar_queue_size() && c->camera_job_limit()
                    && c->camera_queue_size(),
            "queue/history size");
    Require(c->camera_wait_timeout_s() >= 0 && c->camera_phase_timeout_s() > 0 && c->camera_playout_delay_s() >= 0
                    && c->control_timeout_s() > 0 && c->planning_timeout_s() > 0 && c->clock_settle_s() >= 0
                    && c->max_sim_s() >= 0 && c->startup_hold_s() >= 0 && c->timestamp_tolerance_s() > 0
                    && c->routing_timeout_s() > 0 && c->routing_retry_s() > 0 && c->spectator_period_s() > 0,
            "time limits");
    Require(c->wheel_base_m() > 0 && c->max_wheel_steer_deg() > 0 && c->steer_ratio() > 0
                    && c->ego_settle_brake_s() >= 0 && (!c->measure_max_steer() || c->geometry_settle_ticks()),
            "vehicle geometry");
    Require(c->walker_radius_m() > 0 && c->truth_radius_m() >= 0 && c->walker_cross_factor() >= 0
                    && c->walker_cross_factor() <= 1 && c->walker_nav_tries() && c->walker_spawn_raise_m() >= 0
                    && c->walker_default_speed_mps() > 0 && c->traffic_ego_clearance_m() >= 0,
            "traffic");
    Require(!c->use_explicit_spawn()
                    || (c->has_spawn_x() && c->has_spawn_y() && c->has_spawn_z() && c->has_spawn_yaw()),
            "explicit spawn needs x, y, z and yaw");
    Require(!c->route_end_enabled() || (c->has_route_end_x_m() && c->has_route_end_y_m()),
            "route end needs ENU x and y");
    Require(!compass || (c->route_enabled() && c->publish_compass()),
            "Compass mode requires a route and planning frames");
    Require(!c->request_routing() || (c->route_enabled() && apollo && !compass), "request_routing");
    Require(c->route_step_m() > 0 && c->mission_waypoint_step_m() > 0 && c->surface_spacing_m() > 0
                    && c->surface_behind_m() >= 0 && c->surface_ahead_m() >= 0 && c->route_apron_m() >= 0
                    && c->route_preview_length_m() >= 0 && c->project_behind_m() > 0 && c->project_ahead_m() > 0
                    && c->route_search_limit() && c->route_snap_tolerance_m() > 0 && c->goal_radius_m() > 0
                    && c->goal_speed_mps() > 0
                    && (!c->route_enabled() || (c->route_target_speed_mps() > 0 && c->route_distance_m() > 0)),
            "route parameters");
    Require(!c->apply_weather() || !c->weather().empty(), "weather");
    const auto& t = c->tracker();
    Require(!t.module().empty() && t.max_age_s() > 0 && t.speed_preview_s() >= 0 && t.lookahead_min_m() > 0
                    && t.lookahead_base_m() > 0 && t.lookahead_s() >= 0 && t.min_forward_m() > 0
                    && t.stop_speed_mps() >= 0 && t.stop_distance_m() >= 0 && t.reaction_s() >= 0 && t.decel_mps2() > 0
                    && t.overspeed_mps() >= 0,
            "tracker");
    Require(!c->no_rendering_mode() || !(c->publish_cameras() || c->publish_chase_camera()), "RGB requires rendering");
    Require(!c->publish_cameras() || c->cameras_size(), "empty camera rig");
    if (c->publish_cameras() && c->enabled_cameras_size()) {
        std::set<std::string> requested;
        for (const auto& name : c->enabled_cameras())
            Require(requested.insert(name).second, "duplicate enabled_cameras: " + name);
        google::protobuf::RepeatedPtrField<CameraConfig> selected;
        for (const auto& cam : c->cameras())
            if (requested.erase(cam.name()))
                *selected.Add() = cam;
        if (!requested.empty())
            Require(false, "unknown enabled_cameras: " + *requested.begin());
        c->mutable_cameras()->Swap(&selected);
    }
    std::set<std::string> names, channels;
    auto camera = [&](CameraConfig* cam, bool rig) {
        if (rig && !cam->has_post_process_profile() && c->has_post_process_profile())
            cam->set_post_process_profile(c->post_process_profile());
        if (!cam->has_sensor_tick_s())
            cam->set_sensor_tick_s(c->camera_period_s());
        if (!cam->has_render_width())
            cam->set_render_width(cam->width());
        if (!cam->has_render_height())
            cam->set_render_height(cam->height());
        Require(!cam->name().empty() && !cam->channel().empty() && names.insert(cam->name()).second
                        && channels.insert(cam->channel()).second,
                "camera name/channel");
        Require(cam->width() && cam->height() && uint64_t(cam->crop_x()) + cam->width() <= cam->render_width()
                        && uint64_t(cam->crop_y()) + cam->height() <= cam->render_height() && cam->fov_deg() > 0
                        && cam->fov_deg() < 180 && cam->sensor_tick_s() >= dt
                        && (!rig || std::abs(cam->sensor_tick_s() - c->camera_period_s()) < 1e-7),
                "camera geometry/cadence: " + cam->name());
    };
    if (c->publish_cameras())
        for (auto& cam : *c->mutable_cameras())
            camera(&cam, true);
    if (c->dreamview_hd())
        Require(names.count(c->preview_camera()) && !c->preview_channel().empty()
                        && channels.insert(c->preview_channel()).second,
                "Dreamview preview source/channel");
    if (c->publish_chase_camera())
        camera(c->mutable_chase_camera(), false);
    if (c->publish_raw_lidar()) {
        auto* l = c->mutable_raw_lidar();
        ResolveLidar(l, c->planning_period_s(), 900);
        if (!l->has_frame_id())
            l->set_frame_id(l->role_name());
        Require(!l->frame_id().empty() && l->sensor_tick_s() >= dt, "raw lidar frame/tick");
        if (l->has_channel())
            c->set_raw_lidar_channel(l->channel());
    }
    if (surface && !c->compass_route_surface()) {
        auto* l = c->mutable_compass_lidar();
        ResolveLidar(l, c->planning_period_s(), 360);
        if (!l->has_frame_id())
            l->set_frame_id(c->world_frame());
        Require(!l->frame_id().empty(), "semantic lidar frame_id");
        Require(l->sensor_tick_s() >= dt && l->cell_size_m() > 0 && l->road_ahead_m() > 0 && l->road_behind_m() >= 0
                        && l->road_half_width_m() > 0 && l->obstacle_ahead_m() > 0 && l->obstacle_behind_m() >= 0
                        && l->obstacle_half_width_m() > 0 && l->ground_history_s() >= 0 && l->ground_margin_m() >= 0
                        && l->min_box_size_m() > 0 && l->track_gap_s() > 0 && l->velocity_history_weight() >= 0
                        && l->velocity_history_weight() <= 1,
                "semantic lidar decoding");
        if (l->has_channel())
            c->set_compass_frame_channel(l->channel());
    }
    auto endpoint = [&](bool enabled, const std::string& channel, const char* field) {
        if (enabled)
            Require(!channel.empty() && channels.insert(channel).second,
                    std::string(field) + " empty or reused: " + channel);
    };
    endpoint(c->publish_localization(), c->localization_channel(), "localization_channel");
    endpoint(c->publish_chassis(), c->chassis_channel(), "chassis_channel");
    endpoint(c->publish_tf(), c->tf_channel(), "tf_channel");
    endpoint(c->publish_clock(), c->clock_channel(), "clock_channel");
    endpoint(c->publish_raw_lidar(), c->raw_lidar_channel(), "raw_lidar_channel");
    endpoint(c->publish_compass(), c->compass_frame_channel(), "compass_frame_channel");
    endpoint(c->publish_traversable_cloud(), c->traversable_cloud_channel(), "traversable_cloud_channel");
    endpoint(c->publish_truth() && !c->truth_channel().empty(), c->truth_channel(), "truth_channel");
    endpoint(c->publish_perception(), c->perception_channel(), "perception_channel");
    endpoint(c->publish_traffic_lights(), c->traffic_light_channel(), "traffic_light_channel");
    endpoint(c->subscribe_control(), c->control_channel(), "control_channel");
    endpoint(c->subscribe_planning(), lockstep ? c->standard_planning_channel() : c->planning_channel(),
             "planning channel");
    endpoint(c->relay_planning_command() || c->request_routing(), c->planning_command_channel(),
             "planning_command_channel");
    endpoint(c->relay_planning_command(), c->routing_response_channel(), "routing_response_channel");
    endpoint(c->request_routing(), c->lane_follow_service(), "lane_follow_service");
}
}  // namespace apollo::carla_cosim
