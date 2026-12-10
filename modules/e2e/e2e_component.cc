/******************************************************************************
 * Copyright 2024 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the License);
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
 #include "modules/e2e/e2e_component.h"

#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/common/configs/vehicle_config_helper.h"

 #include <cerrno>
 #include <chrono>
 #include <algorithm>
 #include <array>
 #include <cmath>
 #include <cstdint>
 #include <cstdlib>
 #include <cstring>
 #include <fstream>
 #include <future>
 #include <iomanip>
#include <limits>
 #include <mutex>
 #include <sstream>
 #include <string>
 #include <thread>
 #include <vector>

#include "Eigen/Geometry"

 #include "cyber/common/file.h"
#include "cyber/plugin_manager/plugin_manager.h"
 #include "cyber/common/log.h"
 #include "cyber/time/clock.h"
 #include "modules/common_msgs/localization_msgs/localization.pb.h"
 #include "modules/perception/common/algorithm/sensor_manager/sensor_manager.h"
 #include "modules/perception/common/base/camera.h"
 #include "modules/perception/common/camera/common/data_provider.h"
 #include "modules/e2e/util/e2e_object_transform.h"
#include "modules/e2e/util/e2e_training_style_vis.h"
 
 #include "absl/strings/match.h"
 #include "absl/strings/str_cat.h"
 #include "opencv2/imgcodecs.hpp"
 #include "opencv2/calib3d.hpp"
 #include "opencv2/imgproc.hpp"
 
 namespace apollo {
 namespace perception {
 namespace camera {

template <typename T>
std::shared_ptr<T> LoadE2EPlugin(const std::string& type) {
  const std::string class_name = QualifyE2EPluginName(type);
  return std::shared_ptr<T>(
      cyber::plugin_manager::PluginManager::Instance()->CreateInstance<T>(
          class_name));
}
 
 namespace {
 
struct UndistortMaps {
  bool valid = false;
  cv::Mat mapx;  // CV_32FC1
  cv::Mat mapy;  // CV_32FC1
};

struct FillSubTiming {
  double decode_ms = 0.0;
  double undistort_ms = 0.0;
  double resize_ms = 0.0;
  double fill_data_ms = 0.0;
};
 
 // In deployment we use the configured channel order:
 // front, right_front, left_front, rear, left_rear, right_rear.
 std::array<std::string, 6> g_cam_name_by_index = {
     "", "", "", "", "", ""};
 std::array<UndistortMaps, 6> g_undistort_maps;
 bool g_custom_undistort_enabled = false;
 int g_undistort_src_width = -1;
 int g_undistort_src_height = -1;
 
 // Hard-coded plumb_bob intrinsics (deployment-side).
 // Channel order (deploy): 0 front, 1 right_front, 2 left_front,
 // 3 rear, 4 left_rear, 5 right_rear.
 static const std::array<std::array<double, 9>, 6> kCamK = {{
     // CAM_FRONT
     {1011.1555247835, 0.0, 942.5991020307, 0.0, 1011.1789030273,
      543.3719390839, 0.0, 0.0, 1.0},
     // CAM_FRONT_RIGHT
     {1011.1943837789, 0.0, 905.5416751303, 0.0, 1011.448045849,
      567.9461821299, 0.0, 0.0, 1.0},
     // CAM_FRONT_LEFT
     {1014.6468776455, 0.0, 981.0907765826, 0.0, 1014.6039018889,
      541.3898628428, 0.0, 0.0, 1.0},
     // CAM_BACK
     {1002.451350014, 0.0, 992.2856047735, 0.0, 1002.3770185387,
      555.4118553001, 0.0, 0.0, 1.0},
     // CAM_BACK_LEFT
     {1016.8906199301, 0.0, 922.3468114346, 0.0, 1017.1226353894,
      523.749385579, 0.0, 0.0, 1.0},
     // CAM_BACK_RIGHT
     {1016.8906199301, 0.0, 922.3468114346, 0.0, 1017.1226353894,
      523.749385579, 0.0, 0.0, 1.0},
 }};
 
 // D has 8 parameters for plumb_bob in these yaml files.
 static const std::array<std::array<double, 8>, 6> kCamD = {{
     // CAM_FRONT
     {0.7105951422, 0.0269431746, 6.18596e-05, 2.92977e-05,
      -0.0038832512, 1.1070931963, 0.2071234507, -0.0119248108},
     // CAM_FRONT_RIGHT
     {1.484527516, 0.4149733235, 6.1637e-05, 2.37942e-05,
      0.0112129345, 1.8800700156, 0.8988518645, 0.0843306834},
     // CAM_FRONT_LEFT
     {0.9882047724, 0.1687902293, -4.36333e-05, -5.8851e-06,
      0.0022065379, 1.3839132285, 0.4576515892, 0.0245808018},
     // CAM_BACK
     {0.7288896825, 0.0007584723, -0.0001609683, 0.0001351361,
      -0.0063228806, 1.1260143269, 0.1864328655, -0.0235438628},
     // CAM_BACK_LEFT
     {2.8959430727, 0.9516613547, -6.38802e-05, -2.56369e-05,
      0.023773165, 3.2955597957, 1.9860830367, 0.1910923812},
     // CAM_BACK_RIGHT
     {2.8959430727, 0.9516613547, -6.38802e-05, -2.56369e-05,
      0.023773165, 3.2955597957, 1.9860830367, 0.1910923812},
 }};
 
 bool EnsureParentDirForFile(const std::string &file_path) {
   const size_t pos = file_path.find_last_of('/');
   if (pos == std::string::npos) {
     return true;
   }
   const std::string dir =
       (pos == 0) ? std::string("/") : file_path.substr(0, pos);
   return apollo::cyber::common::EnsureDirectory(dir);
 }
 
 void AppendModulePerfLine(const std::string &path, const std::string &line) {
   static std::mutex mu;
   std::lock_guard<std::mutex> lock(mu);
   if (!EnsureParentDirForFile(path)) {
     AERROR << "Failed to create parent directory for e2e perf file: " << path;
     return;
   }
   std::ofstream ofs(path, std::ios::out | std::ios::app);
   if (!ofs.is_open()) {
     AERROR << "Failed to open e2e perf file: " << path;
     return;
   }
   ofs << line << "\n";
 }

// Zero longitudinal/lateral dynamics and curvature; keep spatial path as-is so
// control can brake along the published geometry while speed goes to zero.
void ApplyHoldStopDynamics(apollo::planning::ADCTrajectory *adc_traj) {
  if (adc_traj == nullptr) {
    return;
  }
  for (int i = 0; i < adc_traj->trajectory_point_size(); ++i) {
    auto *tp = adc_traj->mutable_trajectory_point(i);
    tp->mutable_path_point()->set_kappa(0.0);
    tp->set_v(0.0);
    tp->set_a(0.0);
    tp->set_da(0.0);
  }
}

void ApplyImmediateHoldStopProfile(apollo::planning::ADCTrajectory *adc_traj) {
  ApplyHoldStopDynamics(adc_traj);
}

// The localization used for planning is older than the camera frame it is
// paired with (about 0.1 s in the vehicle recordings). Move the pose forward with
// the reported velocity so the published path starts where the vehicle is.
void ExtrapolateEgoPoseToTime(const localization::LocalizationEstimate &loc,
                              double target_time, double *x, double *y,
                              double *heading) {
  if (!loc.has_header() || loc.header().timestamp_sec() <= 0.0 ||
      target_time <= 0.0) {
    return;
  }
  const double dt = std::min(
      0.2, std::max(0.0, target_time - loc.header().timestamp_sec()));
  if (dt < 1e-4) {
    return;
  }
  if (loc.pose().has_linear_velocity()) {
    const double vx = loc.pose().linear_velocity().x();
    const double vy = loc.pose().linear_velocity().y();
    if (std::isfinite(vx) && std::isfinite(vy)) {
      *x += vx * dt;
      *y += vy * dt;
    }
  }
  if (loc.pose().has_angular_velocity()) {
    const double wz = loc.pose().angular_velocity().z();
    if (std::isfinite(wz)) {
      *heading += wz * dt;
      while (*heading > M_PI) *heading -= 2.0 * M_PI;
      while (*heading < -M_PI) *heading += 2.0 * M_PI;
    }
  }
}

bool ExtractPoseHeading(const localization::Pose &pose, double *heading) {
  if (heading == nullptr) return false;
  if (pose.has_heading() && std::isfinite(pose.heading())) {
    *heading = pose.heading();
    return true;
  }
  if (!pose.has_orientation()) return false;
  const auto &q = pose.orientation();
  const bool has_any_component = std::isfinite(q.qw()) ||
                                 std::isfinite(q.qx()) ||
                                 std::isfinite(q.qy()) ||
                                 std::isfinite(q.qz());
  if (!has_any_component) return false;
  const double qx = std::isfinite(q.qx()) ? q.qx() : 0.0;
  const double qy = std::isfinite(q.qy()) ? q.qy() : 0.0;
  const double qz = std::isfinite(q.qz()) ? q.qz() : 0.0;
  double qw = q.qw();
  if (!std::isfinite(qw)) {
    const double squared = 1.0 - qx * qx - qy * qy - qz * qz;
    qw = squared > 0.0 ? std::sqrt(squared) : 0.0;
  }
  Eigen::Quaterniond world_from_imu(qw, qx, qy, qz);
  if (!world_from_imu.coeffs().allFinite() ||
      world_from_imu.norm() < 1e-8) {
    return false;
  }
  world_from_imu.normalize();
  // Apollo orientation is IMU RFU->ENU; convert the ego FLU x-axis into RFU.
  const Eigen::Quaterniond imu_from_ego(
      Eigen::AngleAxisd(M_PI * 0.5, Eigen::Vector3d::UnitZ()));
  const Eigen::Quaterniond world_from_ego = world_from_imu * imu_from_ego;
  const Eigen::Matrix3d rotation = world_from_ego.normalized().toRotationMatrix();
  *heading = std::atan2(rotation(1, 0), rotation(0, 0));
  return std::isfinite(*heading);
}

bool ExtractEgoPoseWorld(const localization::LocalizationEstimate &loc,
                         double *x, double *y, double *z, double *heading) {
  if (!loc.has_pose() || !loc.pose().has_position()) {
    return false;
  }
  const auto &pos = loc.pose().position();
  if (!std::isfinite(pos.x()) || !std::isfinite(pos.y()) ||
      !std::isfinite(pos.z())) {
    return false;
  }
  *x = pos.x();
  *y = pos.y();
  *z = pos.z();
  if (ExtractPoseHeading(loc.pose(), heading)) {
    return true;
  }
  if (!loc.pose().has_orientation()) {
    *heading = 0.0;
    return true;
  }
  return false;
}

void BuildStationaryHoldTrajectory(const PlanningConverterConfig &cfg,
                                   double timestamp, uint32_t seq_num,
                                   double x, double y, double z,
                                   double heading,
                                   apollo::planning::ADCTrajectory *adc_traj) {
  if (adc_traj == nullptr) {
    return;
  }
  adc_traj->Clear();
  auto *header = adc_traj->mutable_header();
  header->set_timestamp_sec(timestamp);
  header->set_sequence_num(seq_num);
  const int n = std::max(2, cfg.num_output_points);
  const double dt = cfg.trajectory_time_step > 0.0 ? cfg.trajectory_time_step
                                                     : 0.05;
  for (int i = 0; i < n; ++i) {
    auto *tp = adc_traj->add_trajectory_point();
    auto *pp = tp->mutable_path_point();
    pp->set_x(x);
    pp->set_y(y);
    pp->set_z(z);
    pp->set_theta(heading);
    pp->set_kappa(0.0);
    pp->set_s(0.0);
    tp->set_v(0.0);
    tp->set_a(0.0);
    tp->set_da(0.0);
    tp->set_relative_time(dt * i);
  }
  adc_traj->set_total_path_length(0.0);
  adc_traj->set_total_path_time(dt * (n - 1));
}

bool TrajectoryHasNonFinite(const apollo::planning::ADCTrajectory &traj) {
  for (int i = 0; i < traj.trajectory_point_size(); ++i) {
    const auto &tp = traj.trajectory_point(i);
    const auto &pp = tp.path_point();
    if (!std::isfinite(pp.x()) || !std::isfinite(pp.y()) ||
        !std::isfinite(pp.z()) || !std::isfinite(pp.theta()) ||
        !std::isfinite(pp.kappa()) || !std::isfinite(tp.v()) ||
        !std::isfinite(tp.a()) || !std::isfinite(tp.da())) {
      return true;
    }
  }
  return false;
}

void ApplyDestinationStopProfile(apollo::planning::ADCTrajectory *adc_traj,
                                 double distance_to_destination_m,
                                 double hold_distance_m,
                                 double max_decel_mps2) {
  if (adc_traj == nullptr || adc_traj->trajectory_point_size() == 0) {
    return;
  }
  const double hold_dist = std::max(0.0, hold_distance_m);
  const double decel = std::max(0.1, max_decel_mps2);
  const bool hold_stop = distance_to_destination_m <= hold_dist;

  for (int i = 0; i < adc_traj->trajectory_point_size(); ++i) {
    auto *tp = adc_traj->mutable_trajectory_point(i);
    const double s = tp->path_point().s();
    const double remain = std::max(0.0, distance_to_destination_m - s);
    const double v_cap =
        hold_stop ? 0.0 : std::sqrt(std::max(0.0, 2.0 * decel * remain));
    // Only points the braking curve actually limits must stop accelerating.
    // E2EMap raises the destination flag as soon as the last routing waypoint
    // is ahead, i.e. for a two-waypoint route from the first frame; clamping
    // every point's acceleration to <= 0 then keeps a stationary car parked
    // 100+ m before the destination.
    const bool capped = tp->v() > v_cap;
    tp->set_v(std::min(tp->v(), v_cap));
    if (hold_stop) {
      tp->set_a(0.0);
      tp->set_da(0.0);
    } else if (capped) {
      tp->set_a(std::min(tp->a(), 0.0));
    }
  }
  if (hold_stop) {
    ApplyHoldStopDynamics(adc_traj);
  }
}
 
 // Reject localization messages with NaN/Inf in pose position or orientation so
 // async "latest" updates cannot poison prev_bev / canbus tensors for all frames.
 bool IsFiniteLocalizationPose(const localization::LocalizationEstimate &loc) {
   if (!loc.has_pose()) {
     return false;
   }
   const auto &pose = loc.pose();
   if (!pose.has_position()) {
     return false;
   }
   const auto &p = pose.position();
   if (!std::isfinite(p.x()) || !std::isfinite(p.y()) ||
       !std::isfinite(p.z())) {
     return false;
   }
   if (pose.has_orientation()) {
     const auto &q = pose.orientation();
     // A finite heading is authoritative; an older message may still contain
     // a partially populated quaternion whose unset proto fields are NaN.
     if (pose.has_heading() && std::isfinite(pose.heading())) {
       return true;
     }
     const bool has_any_component = std::isfinite(q.qw()) ||
                                    std::isfinite(q.qx()) ||
                                    std::isfinite(q.qy()) ||
                                    std::isfinite(q.qz());
     if (!has_any_component || std::isinf(q.qw()) || std::isinf(q.qx()) ||
         std::isinf(q.qy()) || std::isinf(q.qz())) {
       return false;
     }
   }
   return true;
 }
 
 std::string TopicToCameraName(const std::string &topic) {
   if (absl::EndsWith(topic, "/apollo/sensor/camera/front/image")) {
     return "CAM_FRONT";
   }
   if (absl::EndsWith(topic, "/apollo/sensor/camera/right_front/image")) {
     return "CAM_FRONT_RIGHT";
   }
   if (absl::EndsWith(topic, "/apollo/sensor/camera/left_front/image")) {
     return "CAM_FRONT_LEFT";
   }
   if (absl::EndsWith(topic, "/apollo/sensor/camera/rear/image")) {
     return "CAM_BACK";
   }
   if (absl::EndsWith(topic, "/apollo/sensor/camera/left_rear/image")) {
     return "CAM_BACK_LEFT";
   }
   if (absl::EndsWith(topic, "/apollo/sensor/camera/right_rear/image")) {
     return "CAM_BACK_RIGHT";
   }
   return "";
 }
 bool PrepareUndistortMaps(int src_width, int src_height) {
   static std::mutex undistort_mu;
   std::lock_guard<std::mutex> lock(undistort_mu);
   for (auto &um : g_undistort_maps) {
     um.valid = false;
     um.mapx.release();
     um.mapy.release();
   }
   // Generate undistort maps using hard-coded plumb_bob K/D.
   const cv::Size out_size(src_width, src_height);
   bool all_ok = true;
   for (int cam_index = 0; cam_index < 6; ++cam_index) {
     UndistortMaps &um = g_undistort_maps[cam_index];
     um.valid = false;
     um.mapx.release();
     um.mapy.release();
 
     try {
       // K
       cv::Mat K(3, 3, CV_64F);
       const auto &k = kCamK[cam_index];
       K.at<double>(0, 0) = k[0];
       K.at<double>(0, 1) = k[1];
       K.at<double>(0, 2) = k[2];
       K.at<double>(1, 0) = k[3];
       K.at<double>(1, 1) = k[4];
       K.at<double>(1, 2) = k[5];
       K.at<double>(2, 0) = k[6];
       K.at<double>(2, 1) = k[7];
       K.at<double>(2, 2) = k[8];
 
       // D (plumb_bob: 8 params)
       cv::Mat D(8, 1, CV_64F);
       const auto &d = kCamD[cam_index];
       for (int j = 0; j < 8; ++j) {
         D.at<double>(j, 0) = d[j];
       }
 
       cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
       // For plumb_bob, use cv::initUndistortRectifyMap(K, D, R, K, out_size,...)
       cv::initUndistortRectifyMap(K, D, R, K, out_size, CV_32FC1, um.mapx,
                                    um.mapy);
       um.valid = !um.mapx.empty() && !um.mapy.empty();
       if (um.valid) {
         AWARN << "Undistort maps (hardcoded) ready cam_index=" << cam_index
               << " size=" << src_width << "x" << src_height;
       } else {
         all_ok = false;
       }
     } catch (const cv::Exception &e) {
       all_ok = false;
       AERROR << "Hardcoded initUndistortRectifyMap failed cam_index="
              << cam_index << " err=" << e.what();
     }
   }
   g_undistort_src_width = src_width;
   g_undistort_src_height = src_height;
   return all_ok;
 }
 
bool FillDataProviderFromDriversImage(const drivers::Image &camera_msg,
                                      int dst_height, int dst_width,
                                      DataProvider *dp, int cam_index,
                                      FillSubTiming *timing = nullptr) {
  using Clock = std::chrono::steady_clock;
  if (dp == nullptr || dst_height <= 0 || dst_width <= 0) {
    return false;
  }
  const std::string &enc = camera_msg.encoding();
  const uint8_t *raw =
      reinterpret_cast<const uint8_t *>(camera_msg.data().data());
  const size_t nbytes = camera_msg.data().size();
  if (raw == nullptr || nbytes == 0) {
    AERROR << "FillDataProviderFromDriversImage: empty image data";
    return false;
  }

  const bool want_undistort =
      g_custom_undistort_enabled && cam_index >= 0 && cam_index < 6;

  auto do_undistort_resize_fill =
      [&](cv::Mat &src, bool do_undistort) -> bool {
    auto t_ud0 = Clock::now();
    cv::Mat undistorted_or_src = src;
    cv::Mat undistorted;
    if (do_undistort) {
      cv::remap(src, undistorted, g_undistort_maps[cam_index].mapx,
                g_undistort_maps[cam_index].mapy, cv::INTER_LINEAR);
      undistorted_or_src = undistorted;
    }
    auto t_ud1 = Clock::now();

    cv::Mat resized;
    if (undistorted_or_src.rows != dst_height ||
        undistorted_or_src.cols != dst_width) {
      cv::resize(undistorted_or_src, resized,
                 cv::Size(dst_width, dst_height));
    } else {
      resized = undistorted_or_src;
    }
    if (!resized.isContinuous()) {
      resized = resized.clone();
    }
    auto t_rs1 = Clock::now();

    bool ok = dp->FillImageData(dst_height, dst_width, resized.data, "bgr8");
    auto t_fill1 = Clock::now();

    if (timing) {
      timing->undistort_ms +=
          std::chrono::duration<double, std::milli>(t_ud1 - t_ud0).count();
      timing->resize_ms +=
          std::chrono::duration<double, std::milli>(t_rs1 - t_ud1).count();
      timing->fill_data_ms +=
          std::chrono::duration<double, std::milli>(t_fill1 - t_rs1).count();
    }
    return ok;
  };

  if (enc == "jpeg" || enc == "jpg" || enc == "png") {
    auto t_dec0 = Clock::now();
    // Wrap raw data directly -- avoids copying entire JPEG buffer.
    cv::Mat buf_mat(1, static_cast<int>(nbytes), CV_8UC1,
                    const_cast<uint8_t *>(raw));
    cv::Mat decoded = cv::imdecode(buf_mat, cv::IMREAD_COLOR);
    auto t_dec1 = Clock::now();
    if (timing) {
      timing->decode_ms +=
          std::chrono::duration<double, std::milli>(t_dec1 - t_dec0).count();
    }
    if (decoded.empty()) {
      AERROR << "FillDataProviderFromDriversImage: imdecode failed for "
             << enc;
      return false;
    }
    const int src_h = decoded.rows;
    const int src_w = decoded.cols;

    bool do_undistort = want_undistort;
    if (do_undistort) {
      if (g_undistort_src_width != src_w || g_undistort_src_height != src_h ||
          !g_undistort_maps[cam_index].valid) {
        if (!PrepareUndistortMaps(src_w, src_h)) {
          AWARN << "PrepareUndistortMaps failed, disable undistortion this frame.";
          do_undistort = false;
        }
      }
      do_undistort = do_undistort && g_undistort_maps[cam_index].valid;
    }
    return do_undistort_resize_fill(decoded, do_undistort);
  }

  const int mh = static_cast<int>(camera_msg.height());
  const int mw = static_cast<int>(camera_msg.width());
  if (mh <= 0 || mw <= 0) {
    AERROR << "FillDataProviderFromDriversImage: invalid width/height";
    return false;
  }

  size_t step = static_cast<size_t>(camera_msg.step());
  if ((enc == "bgr8" || enc == "rgb8") && step == 0) {
    step = static_cast<size_t>(mw) * 3u;
  }
  if ((enc == "bgr8" || enc == "rgb8") &&
      step < static_cast<size_t>(mw) * 3u) {
    AERROR << "FillDataProviderFromDriversImage: step too small enc=" << enc
           << " w=" << mw << " step=" << step;
    return false;
  }

  static std::once_flag logged_resize_once;
  if (mh != dst_height || mw != dst_width) {
    std::call_once(logged_resize_once, [&]() {
    AWARN << "E2E: camera image " << mw << "x" << mh
          << " will be resized to " << dst_width << "x" << dst_height
          << " (DataProvider/model input).";
    });
  }

  bool do_undistort = want_undistort;
  if (do_undistort) {
    if (g_undistort_src_width != mw || g_undistort_src_height != mh ||
        !g_undistort_maps[cam_index].valid) {
      if (!PrepareUndistortMaps(mw, mh)) {
        AWARN << "PrepareUndistortMaps failed, disable undistortion this frame.";
        do_undistort = false;
      }
    }
    do_undistort = do_undistort && g_undistort_maps[cam_index].valid;
  }

  if (enc == "bgr8") {
    cv::Mat view(mh, mw, CV_8UC3, const_cast<uint8_t *>(raw), step);
    if (!do_undistort && mh == dst_height && mw == dst_width &&
        view.isContinuous()) {
      auto t_f0 = Clock::now();
      bool ok = dp->FillImageData(dst_height, dst_width, raw, "bgr8");
      if (timing) {
        timing->fill_data_ms +=
            std::chrono::duration<double, std::milli>(Clock::now() - t_f0)
                .count();
      }
      return ok;
    }
    return do_undistort_resize_fill(view, do_undistort);
  }
  if (enc == "rgb8") {
    cv::Mat view(mh, mw, CV_8UC3, const_cast<uint8_t *>(raw), step);
    auto t_cvt0 = Clock::now();
    cv::Mat bgr;
    cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
    if (timing) {
      timing->decode_ms +=
          std::chrono::duration<double, std::milli>(Clock::now() - t_cvt0)
              .count();
    }
    return do_undistort_resize_fill(bgr, do_undistort);
  }

  AERROR << "FillDataProviderFromDriversImage: unsupported encoding '" << enc
         << "' (use bgr8, rgb8, jpeg, or png)";
  return false;
}
 
 }  // namespace
 
 bool E2EComponent::InitDetector(
     const e2e::CameraDetectionBEV &detection_param,
     const std::string &model_plugin) {
   E2EInitOptions init_options;
   // Init conf file
   auto plugin_param = detection_param.plugin_param();
   init_options.config_path = plugin_param.config_path();
   init_options.config_file = plugin_param.config_file();
   init_options.gpu_id = detection_param.gpu_id();
 
 
   const std::string& model_name = model_plugin;
   planner_ptr_ = LoadE2EPlugin<BaseE2EModel>(model_name);
   if (planner_ptr_ == nullptr) {
     AERROR << "Failed to create e2e model plugin: " << model_name
            << ". Check planners/<name>/plugins.xml is installed.";
     return false;
   }
   AINFO << "E2E model plugin: " << planner_ptr_->Name();
   if (!planner_ptr_->Init(init_options, runtime_options_)) {
     AERROR << "Failed to init e2e model plugin: " << model_name;
     return false;
   }
   model_input_spec_ = planner_ptr_->InputSpec();
   const int channel_count =
       detection_param.channel().input_camera_channel_name_size();
   if (!model_input_spec_.IsValid() ||
       channel_count != model_input_spec_.num_cameras) {
     AERROR << "Invalid e2e input contract: model=" << model_name
            << " cameras=" << model_input_spec_.num_cameras
            << " configured_channels=" << channel_count
            << " resize=" << model_input_spec_.resize_w << "x"
            << model_input_spec_.resize_h;
     return false;
   }
   image_width_ = model_input_spec_.resize_w;
   image_height_ = model_input_spec_.resize_h;
   AINFO << "E2E model input: cameras=" << model_input_spec_.num_cameras
         << " resize=" << image_width_ << "x" << image_height_
         << " crop=" << model_input_spec_.crop_x << ","
         << model_input_spec_.crop_y << "," << model_input_spec_.crop_w
         << "," << model_input_spec_.crop_h;
   return true;
 }
 
 bool E2EComponent::InitCameraFrame(
     const e2e::CameraDetectionBEV &detection_param) {
   DataProvider::InitOptions init_options;
   init_options.image_height = image_height_;
   init_options.image_width = image_width_;

   init_options.do_undistortion = false;
   init_options.sensor_name = detection_param.camera_name();
   init_options.device_id = detection_param.gpu_id();
   AINFO << "init_options.device_id: " << init_options.device_id
         << " camera_name: " << init_options.sensor_name;
 
   g_custom_undistort_enabled = detection_param.enable_undistortion();
   if (g_custom_undistort_enabled) {
     AINFO << "Custom OpenCV undistortion enabled (hard-coded K/D)";
   } else {
     AINFO << "Custom OpenCV undistortion disabled";
   }
 
   frame_ptr_ = std::make_shared<CameraFrame>();
   const int num = model_input_spec_.num_cameras;
   frame_ptr_->data_provider.resize(num);
   for (int i = 0; i < num; ++i) {
     frame_ptr_->data_provider[i] = std::make_shared<DataProvider>();
     if (!frame_ptr_->data_provider[i]->Init(init_options)) {
       AERROR << "Failed to initialize camera provider index=" << i;
       return false;
     }
   }
   return true;
 }
 
void E2EComponent::Clear() {
  // Stop and drain the inference callback while the camera readers and
  // TensorRT planner it uses are still alive.
  if (trigger_cam_index_ >= 0 &&
      static_cast<size_t>(trigger_cam_index_) < readers_.size()) {
    const auto& trigger_reader = readers_[trigger_cam_index_];
    if (trigger_reader) {
      trigger_reader->Shutdown();
    }
  }
  for (const auto& reader : readers_) {
    if (reader) {
      reader->Shutdown();
    }
  }
  if (routing_response_reader_) {
    routing_response_reader_->Shutdown();
  }
  if (planning_command_reader_) {
    planning_command_reader_->Shutdown();
  }
  if (pad_message_reader_) {
    pad_message_reader_->Shutdown();
  }
  if (localization_reader_) {
    localization_reader_->Shutdown();
  }
  if (chassis_reader_) {
    chassis_reader_->Shutdown();
  }
}

void E2EComponent::StoreRoutingResponse(const routing::RoutingResponse& route) {
  std::lock_guard<std::mutex> lock(mutex_);
  routing_response_.CopyFrom(route);
  has_routing_response_ = true;
}

void E2EComponent::StorePlanningCommand(
    const planning::PlanningCommand& command) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (command.has_lane_follow_command()) {
    routing_response_.CopyFrom(command.lane_follow_command());
    if (command.has_header()) {
      routing_response_.mutable_header()->CopyFrom(command.header());
    }
    has_routing_response_ = true;
  } else {
    routing_response_.Clear();
    has_routing_response_ = false;
  }
}

void E2EComponent::StorePadMessage(const planning::PadMessage& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  pad_message_.CopyFrom(message);
  has_pad_message_ = true;
  if (message.has_action() &&
      message.action() == planning::PadMessage::CLEAR_PLANNING) {
    // Match planning_component behavior. CLEAR_PLANNING invalidates the
    // lane-follow command until a new command arrives.
    routing_response_.Clear();
    has_routing_response_ = false;
  }
}

 bool E2EComponent::InitListeners(
     const e2e::E2EConfig &e2e_config) {
   size_t cam_idx = 0;
   for (const auto &channel :
        e2e_config.camera_detection().channel().input_camera_channel_name()) {
     std::shared_ptr<cyber::Reader<drivers::Image>> reader;
     const auto camera_name = TopicToCameraName(channel);
     if (cam_idx < 6) {
       g_cam_name_by_index[cam_idx] = camera_name;
       if (camera_name.empty()) {
         AWARN << "Unknown camera topic mapping for index=" << cam_idx
               << " topic=" << channel;
       }
     }
     apollo::cyber::ReaderConfig cam_cfg;
     cam_cfg.channel_name = channel;
     // Keep a few frames so each e2e frame can pick the image closest to the
     // trigger time; the cameras reach us staggered by ~100 ms.
     cam_cfg.qos_profile.set_depth(
         static_cast<uint32_t>(camera_history_depth_));
     cam_cfg.pending_queue_size =
         static_cast<uint32_t>(camera_history_depth_);
     if (model_input_spec_.num_cameras == 1 || camera_name == "CAM_BACK") {
       trigger_cam_index_ = static_cast<int>(cam_idx);
       reader = node_->CreateReader<drivers::Image>(
           cam_cfg, [&](const std::shared_ptr<drivers::Image> &msg) {
             OnReceiveImage(msg);
           });
     } else {
       reader = node_->CreateReader<drivers::Image>(cam_cfg);
     }
     readers_.emplace_back(reader);
     ++cam_idx;
   }
   if (trigger_cam_index_ < 0) {
     AWARN << "No "
              "/apollo/sensor/camera/rear/image channel configured; no frame "
              "will trigger E2E and camera sync cannot pin the trigger frame";
   }
 
  if (!e2e_config.planning_command_topic().empty()) {
    cyber::ReaderConfig command_config;
    command_config.channel_name = e2e_config.planning_command_topic();
    command_config.qos_profile.set_history(cyber::proto::HISTORY_KEEP_LAST);
    command_config.qos_profile.set_depth(1);
    command_config.qos_profile.set_reliability(
        cyber::proto::RELIABILITY_RELIABLE);
    command_config.qos_profile.set_durability(
        cyber::proto::DURABILITY_TRANSIENT_LOCAL);
    planning_command_reader_ =
        node_->CreateReader<planning::PlanningCommand>(
            command_config,
            [this](const std::shared_ptr<planning::PlanningCommand>& command) {
              if (command != nullptr) {
                StorePlanningCommand(*command);
              }
            });
    if (!planning_command_reader_) {
      AERROR << "Cannot subscribe to " << command_config.channel_name;
      return false;
    }
  } else {
    routing_response_reader_ = node_->CreateReader<routing::RoutingResponse>(
        e2e_config.routing_response_topic(),
        [this](const std::shared_ptr<routing::RoutingResponse>& route) {
          StoreRoutingResponse(*route);
        });
    if (!routing_response_reader_) {
      AERROR << "Cannot subscribe to " << e2e_config.routing_response_topic();
      return false;
    }
  }

  if (!e2e_config.planning_pad_topic().empty()) {
    pad_message_reader_ = node_->CreateReader<planning::PadMessage>(
        e2e_config.planning_pad_topic(),
        [this](const std::shared_ptr<planning::PadMessage>& message) {
          if (message != nullptr) {
            StorePadMessage(*message);
          }
        });
    if (!pad_message_reader_) {
      AERROR << "Cannot subscribe to " << e2e_config.planning_pad_topic();
      return false;
    }
  }

   apollo::cyber::ReaderConfig localization_cfg;
   localization_cfg.channel_name = e2e_config.localization_topic();
   localization_cfg.pending_queue_size = 20;
   localization_cfg.qos_profile.set_depth(20);
   localization_reader_ = node_->CreateReader<localization::LocalizationEstimate>(
       localization_cfg,
       [this](const std::shared_ptr<localization::LocalizationEstimate>& localization) {
         if (!localization) {
           return;
         }
         if (!IsFiniteLocalizationPose(*localization)) {
           AWARN << "[E2E_SAFETY] Drop LocalizationEstimate: non-finite pose; "
                    "keeping previous localization.";
           return;
         }
         ADEBUG << "Received localization data: run localization callback."
                << localization->header().DebugString();
         std::lock_guard<std::mutex> lock(mutex_);
         localization_.CopyFrom(*localization);
         const double msg_ts =
             localization->has_header() ? localization->header().timestamp_sec()
                                        : 0.0;
         if (!localization_buffer_.empty() && msg_ts > 0.0 &&
             localization_buffer_.back().has_header()) {
           const double back_ts =
               localization_buffer_.back().header().timestamp_sec();
           // Replay restarts and bag switches move time backwards. Drop the
           // old window instead of letting it pin the 3 s trim.
           if (back_ts > 0.0 && msg_ts < back_ts - 0.5) {
             localization_buffer_.clear();
           }
         }
         localization_buffer_.push_back(*localization);
         const double newest = localization_buffer_.back().has_header()
                                   ? localization_buffer_.back()
                                         .header()
                                         .timestamp_sec()
                                   : 0.0;
         while (!localization_buffer_.empty() && newest > 0.0) {
           const double oldest = localization_buffer_.front().has_header()
                                     ? localization_buffer_.front()
                                           .header()
                                           .timestamp_sec()
                                     : 0.0;
           if (oldest > 0.0 && newest - oldest > 3.0) {
             localization_buffer_.pop_front();
           } else {
             break;
           }
         }
       });
 
   chassis_reader_ = node_->CreateReader<canbus::Chassis>(
       e2e_config.chassis_topic(),
       [this](const std::shared_ptr<canbus::Chassis>& chassis) {
         ADEBUG << "Received chassis data: run chassis callback."
                << chassis->header().DebugString();
         std::lock_guard<std::mutex> lock(mutex_);
         chassis_.CopyFrom(*chassis);
       });
 
   return true;
 }
 
 bool E2EComponent::InitTransformWrapper(
     const e2e::CameraDetectionBEV &detection_param) {
   trans_wrapper_.reset(new onboard::TransformWrapper());
   // tf_camera_frame_id
   trans_wrapper_->Init(detection_param.frame_id());
   return true;
 }
 
 bool E2EComponent::Init() {
   e2e::E2EConfig e2e_config;
   if (!GetProtoConfig(&e2e_config)) {
     AERROR << "Load camera detection 3d component config failed!";
     return false;
   }
 
   if (e2e_config.image_cpu_threads() < 1) {
     AERROR << "image_cpu_threads must be positive";
     return false;
   }
   // Camera-level parallelism is already provided by the six fill workers.
   // OpenCV's OpenMP backend otherwise starts a full-machine worker pool;
   // its active waiting alone saturated ~13 cores during 10 Hz playback.
   // Set once at startup, never from the concurrently running image tasks.
   cv::setNumThreads(e2e_config.image_cpu_threads());
   AINFO << "E2E OpenCV threads per operation: " << cv::getNumThreads();

   ego_traj_cumulative_ = e2e_config.offline_vis_ego_traj_cumulative();
 
   online_save_vis_ = e2e_config.online_save_visualization();
   online_vis_root_ = e2e_config.online_visualization_output_dir();
   if (online_save_vis_ && online_vis_root_.empty()) {
     online_vis_root_ = "/tmp/e2e_online_vis";
   }
   if (e2e_config.has_debug_stats_log_path() &&
       !e2e_config.debug_stats_log_path().empty()) {
     debug_stats_log_path_ = e2e_config.debug_stats_log_path();
   }
   if (e2e_config.has_module_perf_log_path() &&
       !e2e_config.module_perf_log_path().empty()) {
     module_perf_log_path_ = e2e_config.module_perf_log_path();
   }
  if (e2e_config.has_io_dump_default_path() &&
      !e2e_config.io_dump_default_path().empty()) {
    io_dump_default_path_ = e2e_config.io_dump_default_path();
  }
  enable_perf_log_ = e2e_config.enable_perf_log();
  enable_debug_log_ = e2e_config.enable_debug_log();
  enable_postprocessing_ = e2e_config.enable_postprocessing();
  enable_destination_stop_ = e2e_config.enable_destination_stop();
  scene_guard_.SetRouteDepartureEnabled(e2e_config.enable_route_departure());
  destination_stop_hold_distance_m_ =
      e2e_config.has_destination_stop_hold_distance_m()
          ? e2e_config.destination_stop_hold_distance_m()
          : 0.5;
  destination_stop_max_decel_mps2_ =
      e2e_config.has_destination_stop_max_decel_mps2()
          ? e2e_config.destination_stop_max_decel_mps2()
          : 1.5;
  enable_off_map_stop_ = e2e_config.enable_off_map_stop();
  off_map_lane_boundary_margin_m_ =
      e2e_config.has_off_map_lane_boundary_margin_m()
          ? e2e_config.off_map_lane_boundary_margin_m()
          : 0.2;
  off_map_hdmap_search_radius_m_ =
      e2e_config.has_off_map_hdmap_search_radius_m()
          ? e2e_config.off_map_hdmap_search_radius_m()
          : 5.0;
  enable_no_routing_hold_stop_ = e2e_config.enable_no_routing_hold_stop();
  enable_camera_sync_wait_ = e2e_config.enable_camera_sync_wait();
  camera_sync_tolerance_ms_ = e2e_config.camera_sync_tolerance_ms();
  camera_sync_wait_timeout_ms_ = e2e_config.camera_sync_wait_timeout_ms();
  // A/B without editing the config: APOLLO_E2E_CAMERA_SYNC=1 turns waiting on,
  // =0 forces it off. Optional companion values override the timing knobs.
  if (const char *sync_env = std::getenv("APOLLO_E2E_CAMERA_SYNC");
      sync_env != nullptr && sync_env[0] != '\0') {
    enable_camera_sync_wait_ = sync_env[0] != '0';
  }
  if (const char *tol_env = std::getenv("APOLLO_E2E_CAMERA_SYNC_TOL_MS");
      tol_env != nullptr && tol_env[0] != '\0') {
    camera_sync_tolerance_ms_ = std::atof(tol_env);
  }
  if (const char *timeout_env = std::getenv("APOLLO_E2E_CAMERA_SYNC_TIMEOUT_MS");
      timeout_env != nullptr && timeout_env[0] != '\0') {
    camera_sync_wait_timeout_ms_ = std::atof(timeout_env);
  }
  if (enable_camera_sync_wait_ &&
      (camera_sync_wait_timeout_ms_ <= 0.0 ||
       camera_sync_tolerance_ms_ <= 0.0)) {
    AERROR << "enable_camera_sync_wait needs positive tolerance and timeout, "
              "got tolerance_ms="
           << camera_sync_tolerance_ms_
           << " timeout_ms=" << camera_sync_wait_timeout_ms_;
    return false;
  }
  AINFO << "Camera sync wait: "
        << (enable_camera_sync_wait_ ? "on" : "off")
        << " tolerance_ms=" << camera_sync_tolerance_ms_
        << " timeout_ms=" << camera_sync_wait_timeout_ms_;
  camera_history_depth_ = e2e_config.camera_history_depth();
  if (const char *depth_env = std::getenv("APOLLO_E2E_CAMERA_HISTORY_DEPTH");
      depth_env != nullptr && depth_env[0] != '\0') {
    camera_history_depth_ = std::atoi(depth_env);
  }
  if (camera_history_depth_ < 1) {
    AERROR << "camera_history_depth must be >= 1, got "
           << camera_history_depth_;
    return false;
  }
  AINFO << "Camera reader history depth: " << camera_history_depth_;
  const double turn_heading_diff_thr_deg =
      e2e_config.has_turn_heading_diff_thr_deg()
          ? e2e_config.turn_heading_diff_thr_deg()
          : 45.0;
  const double turn_heading_lookahead_m =
      e2e_config.has_turn_heading_lookahead_m()
          ? e2e_config.turn_heading_lookahead_m()
          : 8.0;

  std::string routing_debug_log_path =
      "e2e_log/e2e_routing_debug.log";
  if (e2e_config.has_routing_debug_log_path() &&
      !e2e_config.routing_debug_log_path().empty()) {
    routing_debug_log_path = e2e_config.routing_debug_log_path();
  }
  const bool enable_routing_debug_log = e2e_config.enable_routing_debug_log();
  runtime_options_.debug_stats_log_path = debug_stats_log_path_;
  runtime_options_.io_dump_default_path = io_dump_default_path_;
  runtime_options_.enable_debug_log = enable_debug_log_;
  runtime_options_.enable_routing_debug_log = enable_routing_debug_log;
  runtime_options_.routing_debug_log_path = routing_debug_log_path;
  runtime_options_.turn_heading_diff_thr_deg = turn_heading_diff_thr_deg;
  runtime_options_.turn_heading_lookahead_m = turn_heading_lookahead_m;
  runtime_options_.enable_off_map_stop = enable_off_map_stop_;
  runtime_options_.off_map_lane_boundary_margin_m =
      off_map_lane_boundary_margin_m_;
  runtime_options_.off_map_hdmap_search_radius_m =
      off_map_hdmap_search_radius_m_;
  runtime_options_.enable_no_routing_hold_stop = enable_no_routing_hold_stop_;
  runtime_options_.enable_postprocessing = enable_postprocessing_;
  scene_guard_.SetOffMapGuardParams(enable_off_map_stop_,
                                    off_map_lane_boundary_margin_m_,
                                    off_map_hdmap_search_radius_m_);
  const auto &vehicle_param =
      apollo::common::VehicleConfigHelper::GetConfig().vehicle_param();
  scene_guard_.SetVehicleBox(vehicle_param.front_edge_to_center(),
                             vehicle_param.back_edge_to_center(),
                             vehicle_param.left_edge_to_center(),
                             vehicle_param.right_edge_to_center());
  const double min_turn_radius = vehicle_param.min_turn_radius();
  const double vehicle_max_kappa =
      min_turn_radius > 0.1 ? 1.0 / min_turn_radius : 0.4;
  scene_guard_.SetNoRoutingHoldStopEnabled(enable_no_routing_hold_stop_);
  scene_guard_.SetTurnParams(turn_heading_diff_thr_deg,
                             turn_heading_lookahead_m);
  stop_line_hold_distance_m_ = e2e_config.stop_line_hold_distance_m();
  scene_guard_.SetStopLineHoldDistance(stop_line_hold_distance_m_);
  // TensorRT FP16/FP32:
  // - ForceTrtFp32() only treats "1" as FP32; empty string behaves like FP16.
  // - If env is unset, default to FP32 for deployed-model stability.
  // - If env exists but is empty, rewrite it to "1" to avoid empty-string edge case.
  // - If env is non-empty, respect external setting.
  // Delete *.trt.engine cache after changing precision setting.
  const char *force_fp32_env = std::getenv("APOLLO_ONNX_TRT_FORCE_FP32");
  if (force_fp32_env == nullptr) {
    setenv("APOLLO_ONNX_TRT_FORCE_FP32", "1", 0);
    AINFO << "E2E: default TRT FP32; export APOLLO_ONNX_TRT_FORCE_FP32=0 "
             "for FP16 (delete .trt.engine cache after change).";
  } else if (force_fp32_env[0] == '\0') {
    setenv("APOLLO_ONNX_TRT_FORCE_FP32", "1", 1);
    AINFO << "E2E: APOLLO_ONNX_TRT_FORCE_FP32 is empty; reset to 1 (FP32). "
             "Set to 0 for FP16 (delete .trt.engine cache after change).";
  } else {
    AINFO << "E2E: TRT precision from env APOLLO_ONNX_TRT_FORCE_FP32="
          << force_fp32_env;
  }

  E2EPipelineTypes pipeline_types;
  std::string pipeline_error;
  if (!ResolveE2EPipelineTypes(e2e_config, &pipeline_types, &pipeline_error)) {
    AERROR << "Invalid e2e pipeline config: " << pipeline_error;
    return false;
  }
  const auto& model_type = pipeline_types.model;
  if (e2e_config.pipeline().has_input() || e2e_config.pipeline().has_output()) {
    AWARN << "Legacy pipeline input/output selectors are deprecated; "
             "planner Step() owns the model lifecycle and trajectory "
             "conversion is a shared runtime utility";
  }
  if (!InitDetector(e2e_config.camera_detection(), model_type)) {
    return false;
  }
  AINFO << "E2E planner=" << planner_ptr_->Name()
        << " (planner owns input packing and temporal state)";
  if (!InitCameraFrame(e2e_config.camera_detection()) ||
      !InitListeners(e2e_config)) {
    return false;
  }
 
   if (online_save_vis_) {
     if (!apollo::cyber::common::EnsureDirectory(online_vis_root_)) {
       AERROR << "Cannot create online_visualization_output_dir '"
              << online_vis_root_ << "': " << strerror(errno)
              << ". Trying /tmp/e2e_online_vis (Docker-friendly).";
       online_vis_root_ = "/tmp/e2e_online_vis";
       if (!apollo::cyber::common::EnsureDirectory(online_vis_root_)) {
         AERROR << "Fallback dir also failed: " << strerror(errno)
                << ". Disabling online_save_visualization.";
         online_save_vis_ = false;
       }
     }
     if (online_save_vis_) {
       AINFO << "Online visualization output directory: " << online_vis_root_;
     }
   }
 
   timestamp_offset_ = e2e_config.camera_detection().timestamp_offset();
   InitTransformWrapper(e2e_config.camera_detection());
 
   perception_writer_ = node_->CreateWriter<PerceptionObstacles>(
       e2e_config.output_obstacles_channel_name());
   prediction_writer_ = node_->CreateWriter<prediction::PredictionObstacles>(
       e2e_config.output_prediction_channel_name());
   planning_writer_ = node_->CreateWriter<apollo::planning::ADCTrajectory>(
       e2e_config.output_planning_channel_name());

   PlanningConverterConfig pc_cfg;
  pc_cfg.num_output_points =
      e2e_config.has_planning_num_output_points()
          ? e2e_config.planning_num_output_points()
          : 60;
  pc_cfg.trajectory_time_step =
      e2e_config.has_planning_trajectory_time_step()
          ? e2e_config.planning_trajectory_time_step()
          : 0.05;
  pc_cfg.speed_cfg.max_velocity_mps =
      e2e_config.has_planning_speed_max_velocity_mps()
          ? e2e_config.planning_speed_max_velocity_mps()
          : pc_cfg.speed_cfg.max_velocity_mps;
  pc_cfg.speed_cfg.max_acceleration_mps2 =
      e2e_config.has_planning_speed_max_acceleration_mps2()
          ? e2e_config.planning_speed_max_acceleration_mps2()
          : pc_cfg.speed_cfg.max_acceleration_mps2;
  pc_cfg.speed_cfg.min_acceleration_mps2 =
      e2e_config.has_planning_speed_min_acceleration_mps2()
          ? e2e_config.planning_speed_min_acceleration_mps2()
          : pc_cfg.speed_cfg.min_acceleration_mps2;
  pc_cfg.speed_cfg.max_jerk_mps3 =
      e2e_config.has_planning_speed_max_jerk_mps3()
          ? e2e_config.planning_speed_max_jerk_mps3()
          : pc_cfg.speed_cfg.max_jerk_mps3;
  pc_cfg.speed_cfg.max_lateral_acceleration_mps2 =
      e2e_config.has_planning_speed_max_lateral_acceleration_mps2()
          ? e2e_config.planning_speed_max_lateral_acceleration_mps2()
          : pc_cfg.speed_cfg.max_lateral_acceleration_mps2;
  const double configured_max_kappa =
      e2e_config.has_planning_max_kappa()
          ? e2e_config.planning_max_kappa()
          : vehicle_max_kappa;
  pc_cfg.max_kappa =
      std::isfinite(configured_max_kappa) && configured_max_kappa > 0.0
          ? std::min(configured_max_kappa, vehicle_max_kappa)
          : vehicle_max_kappa;
  pc_cfg.obstacle_stop_min_confidence =
      e2e_config.planning_obstacle_stop_min_confidence();
  obstacle_stop_clear_after_s_ =
      e2e_config.planning_obstacle_stop_clear_after_s();
  if (!std::isfinite(obstacle_stop_clear_after_s_) ||
      obstacle_stop_clear_after_s_ < 0.0) {
    AERROR << "planning_obstacle_stop_clear_after_s must be finite and nonnegative";
    return false;
  }
  pc_cfg.vehicle_front_edge_m = vehicle_param.front_edge_to_center();
  pc_cfg.vehicle_back_edge_m = vehicle_param.back_edge_to_center();
  planning_converter_cfg_ = pc_cfg;
  prediction_points_ = std::min(pc_cfg.num_output_points, 100);
  prediction_dt_ = pc_cfg.trajectory_time_step;
  E2EOutputInitOptions output_init;
  output_init.enable_postprocessing = enable_postprocessing_;
  output_init.num_output_points = pc_cfg.num_output_points;
  output_init.trajectory_time_step = pc_cfg.trajectory_time_step;
  output_init.max_velocity_mps = pc_cfg.speed_cfg.max_velocity_mps;
  output_init.max_acceleration_mps2 = pc_cfg.speed_cfg.max_acceleration_mps2;
  output_init.min_acceleration_mps2 = pc_cfg.speed_cfg.min_acceleration_mps2;
  output_init.max_jerk_mps3 = pc_cfg.speed_cfg.max_jerk_mps3;
  output_init.max_lateral_acceleration_mps2 =
      pc_cfg.speed_cfg.max_lateral_acceleration_mps2;
  // Model-specific corrections belong to the planner. The common converter
  // must not flatten FlowAD's straight branch using a VAD export workaround.
  output_init.straight_debias_enable = false;
  output_init.straight_debias_strength = 0.0;
  output_init.lane_boundary_margin_m = off_map_lane_boundary_margin_m_;
  output_init.lane_pull = e2e_config.planning_lane_pull();
  output_init.max_kappa = pc_cfg.max_kappa;
  output_init.max_step_m = e2e_config.planning_max_step_m();
  output_init.obstacle_corridor_half_width_m =
      vehicle_param.width() * 0.5 + off_map_lane_boundary_margin_m_;
  output_init.obstacle_stop_buffer_m =
      e2e_config.planning_obstacle_stop_buffer_m();
  output_init.obstacle_stop_min_confidence =
      e2e_config.planning_obstacle_stop_min_confidence();
  output_init.vehicle_front_edge_m = vehicle_param.front_edge_to_center();
  output_init.vehicle_back_edge_m = pc_cfg.vehicle_back_edge_m;
  output_init.enable_obstacle_bypass = e2e_config.enable_obstacle_bypass();
  if (!output_.Init(output_init)) {
    AERROR << "E2E output plugin init failed";
    return false;
  }

  E2EObjectTrackerOptions tracker_options;
  bool tracker_options_overridden = false;
  if (const char *coast_env = std::getenv("APOLLO_E2E_NO_COAST");
      coast_env != nullptr && coast_env[0] != '\0' && coast_env[0] != '0') {
    tracker_options.emit_coasted = false;
    tracker_options_overridden = true;
    AINFO << "E2E: coasted-track publication disabled (diagnostic)";
  }
  if (const char *gate_env = std::getenv("APOLLO_E2E_NO_KALMAN_GATE");
      gate_env != nullptr && gate_env[0] != '\0' && gate_env[0] != '0') {
    tracker_options.enable_kalman_gate = false;
    tracker_options_overridden = true;
    AINFO << "E2E: Kalman association gate disabled (diagnostic)";
  }
  if (tracker_options_overridden) {
    object_tracker_ = E2EObjectTracker(tracker_options);
  }
  if (const char *nms_env = std::getenv("APOLLO_E2E_NO_NMS");
      nms_env != nullptr && nms_env[0] != '\0' && nms_env[0] != '0') {
    publish_nms_enabled_ = false;
    AINFO << "E2E: class-aware publish NMS disabled (diagnostic)";
  }

  AINFO << "Init E2EComponent successfully!"
        << " online_save_vis=" << online_save_vis_
        << " enable_perf_log=" << enable_perf_log_
        << " enable_debug_log=" << enable_debug_log_
        << " enable_postprocessing=" << enable_postprocessing_
       << " enable_destination_stop=" << enable_destination_stop_
       << " destination_stop_hold_distance_m="
       << destination_stop_hold_distance_m_
       << " destination_stop_max_decel_mps2="
       << destination_stop_max_decel_mps2_
       << " enable_off_map_stop=" << enable_off_map_stop_
       << " off_map_lane_boundary_margin_m="
       << off_map_lane_boundary_margin_m_
       << " off_map_hdmap_search_radius_m=" << off_map_hdmap_search_radius_m_
       << " enable_no_routing_hold_stop=" << enable_no_routing_hold_stop_
        << " enable_routing_debug_log=" << enable_routing_debug_log
        << " turn_heading_diff_thr_deg=" << turn_heading_diff_thr_deg
        << " turn_heading_lookahead_m=" << turn_heading_lookahead_m
        << " debug_stats_file=" << debug_stats_log_path_
        << " module_perf_file=" << module_perf_log_path_
        << " routing_debug_file=" << routing_debug_log_path
       << " io_dump_default_file=" << io_dump_default_path_
       << " planning_num_output_points=" << pc_cfg.num_output_points
       << " planning_trajectory_time_step=" << pc_cfg.trajectory_time_step
       << " planning_speed_max_velocity_mps=" << pc_cfg.speed_cfg.max_velocity_mps
       << " planning_speed_max_acceleration_mps2=" << pc_cfg.speed_cfg.max_acceleration_mps2
       << " planning_speed_min_acceleration_mps2=" << pc_cfg.speed_cfg.min_acceleration_mps2
       << " planning_speed_max_jerk_mps3=" << pc_cfg.speed_cfg.max_jerk_mps3
       << " planning_speed_max_lateral_acceleration_mps2="
       << pc_cfg.speed_cfg.max_lateral_acceleration_mps2
       << " planning_max_kappa=" << pc_cfg.max_kappa
       << " vehicle_front_edge_m=" << pc_cfg.vehicle_front_edge_m
       << " vehicle_back_edge_m=" << pc_cfg.vehicle_back_edge_m
       << " planning_obstacle_stop_min_confidence="
       << pc_cfg.obstacle_stop_min_confidence
       << " planning_obstacle_stop_clear_after_s="
       << obstacle_stop_clear_after_s_;
   return true;
 }
 

 void E2EComponent::CameraToWorldCoor(
     const Eigen::Affine3d &camera2world, std::vector<base::ObjectPtr> *objs) {
   // Velocity is a sensor-frame vector like the heading, so it must be rotated
   // with the box. The tracker predicts in world coordinates and unconfirmed
   // tracks publish the detector velocity directly.
   TransformObjectsToWorld(camera2world, objs, prediction_points_);
 }
 
 int E2EComponent::ConvertObjectToPb(
     const base::ObjectPtr &object_ptr, PerceptionObstacle *pb_msg,
     prediction::PredictionObstacle *prediction_msg) {
   if (!object_ptr || !pb_msg) {
     return cyber::FAIL;
   }
   pb_msg->set_id(object_ptr->track_id);
 
   apollo::common::Point3D *obj_center = pb_msg->mutable_position();
   obj_center->set_x(object_ptr->center(0));
   obj_center->set_y(object_ptr->center(1));
   obj_center->set_z(object_ptr->center(2));
 
   pb_msg->set_length(object_ptr->size(0));
   pb_msg->set_width(object_ptr->size(1));
   pb_msg->set_height(object_ptr->size(2));
   // Dreamview Plus scales box height by confidence when it is below 1.
   // An unset confidence is 0, so every box collapses onto the ground.
   pb_msg->set_confidence(1.0);
 
   pb_msg->set_theta(object_ptr->theta);
 
   // for camera results, set object's center as anchor point
   pb_msg->set_type(static_cast<PerceptionObstacle::Type>(object_ptr->type));
   pb_msg->set_sub_type(
       static_cast<PerceptionObstacle::SubType>(object_ptr->sub_type));
   pb_msg->set_timestamp(object_ptr->latest_tracked_time);  // in seconds.
   pb_msg->set_tracking_time(object_ptr->tracking_time);
   auto* velocity = pb_msg->mutable_velocity();
   velocity->set_x(object_ptr->velocity.x());
   velocity->set_y(object_ptr->velocity.y());
   velocity->set_z(object_ptr->velocity.z());
 
   pb_msg->set_height_above_ground(object_ptr->size(2));

   // Dreamview Plus draws an obstacle only when polygon_point is set.
   const double hx = object_ptr->size(0) * 0.5;
   const double hy = object_ptr->size(1) * 0.5;
   const double cth = std::cos(object_ptr->theta);
   const double sth = std::sin(object_ptr->theta);
   const double z0 = object_ptr->center(2) - object_ptr->size(2) * 0.5;
   const double corners[4][2] = {{hx, hy}, {hx, -hy}, {-hx, -hy}, {-hx, hy}};
   for (const auto &corner : corners) {
     auto *pt = pb_msg->add_polygon_point();
     pt->set_x(object_ptr->center(0) + corner[0] * cth - corner[1] * sth);
     pt->set_y(object_ptr->center(1) + corner[0] * sth + corner[1] * cth);
     pt->set_z(z0);
   }
 
   // prediction msg
   prediction_msg->mutable_perception_obstacle()->CopyFrom(*pb_msg);
   prediction_msg->set_timestamp(object_ptr->latest_tracked_time);
   const double period =
       prediction_dt_ * std::max(prediction_points_ - 1, 0);
   prediction_msg->set_predicted_period(period);
   prediction::Trajectory* traj = prediction_msg->add_trajectory();
   const int last = std::max(prediction_points_ - 1, 0);
   for (int i = 0; i < prediction_points_; ++i) {
     apollo::common::TrajectoryPoint* temp_point = traj->add_trajectory_point();
     temp_point->mutable_path_point()->set_x(object_ptr->drops[i](0));
     temp_point->mutable_path_point()->set_y(object_ptr->drops[i](1));
     temp_point->set_relative_time(prediction_dt_ * i);
   }
   if (sqrt(pow((object_ptr->drops[last](1) - object_ptr->center(1)), 2) +
            pow((object_ptr->drops[last](0) - object_ptr->center(0)), 2)) > 0.3) {
     prediction_msg->set_is_static(false);
   } else {
     prediction_msg->set_is_static(true);
   }
 
   return cyber::SUCC;
 }
 
 int E2EComponent::MakePerceptionProtobufMsg(
     double msg_timestamp, int seq_num,
     const std::vector<base::ObjectPtr> &objects,
     PerceptionObstacles *obstacles,
     prediction::PredictionObstacles *prediction_obstacles) {
   double publish_time = apollo::cyber::Clock::NowInSeconds();
   apollo::common::Header header;
   header.set_timestamp_sec(publish_time);
   header.set_module_name("perception_e2e");
   header.set_sequence_num(seq_num);
   // in nanosecond
   // PnC would use lidar timestamp to predict
   header.set_lidar_timestamp(static_cast<uint64_t>(msg_timestamp * 1e9));
   header.set_camera_timestamp(static_cast<uint64_t>(msg_timestamp * 1e9));
 
   *obstacles->mutable_header() = header;
   header.set_module_name("prediction_e2e");
   *prediction_obstacles->mutable_header() = header;
 
   // write out obstacles in world coordinates
   for (const auto &obj : objects) {
     PerceptionObstacle *obstacle = obstacles->add_perception_obstacle();
     prediction::PredictionObstacle *prediction_obstacle = prediction_obstacles->add_prediction_obstacle();
     if (ConvertObjectToPb(obj, obstacle, prediction_obstacle) != cyber::SUCC) {
       AERROR << "ConvertObjectToPb failed, Object:" << obj->ToString();
       return cyber::FAIL;
     }
   }
 
   return cyber::SUCC;
 }

bool E2EComponent::HandleTransientCameraFault(const std::string &detail,
                                            double msg_timestamp,
                                            E2ESafetyStopReason reason,
                                            int *streak) {
  obstacle_clear_evidence_ = {};
  if (streak == nullptr) {
    return true;
  }
  ++(*streak);
  if (*streak < kCamDegradeStreakThreshold) {
    if (*streak == 1) {
      AWARN << "[E2E_SAFETY] Transient camera fault, skip this frame (keep last "
               "planning): "
            << detail;
    }
    return true;
  }
  PublishDegradedHoldStopTrajectory(msg_timestamp, detail, reason);
  return true;
}

bool E2EComponent::PublishDegradedHoldStopTrajectory(
    double msg_timestamp, const std::string &detail,
    E2ESafetyStopReason reason) {
  if (!planning_writer_) {
    return false;
  }
  localization::LocalizationEstimate loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    loc.CopyFrom(localization_);
  }
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double heading = 0.0;
  if (ExtractEgoPoseWorld(loc, &x, &y, &z, &heading)) {
    has_last_hold_pose_ = true;
    last_hold_x_ = x;
    last_hold_y_ = y;
    last_hold_z_ = z;
    last_hold_heading_ = heading;
  } else if (has_last_hold_pose_) {
    x = last_hold_x_;
    y = last_hold_y_;
    z = last_hold_z_;
    heading = last_hold_heading_;
    AWARN << "[E2E_SAFETY] degraded hold-stop reuses last valid pose";
  } else {
    AERROR << "[E2E_SAFETY] no valid pose, skip publishing hold-stop: "
           << detail;
    safety_terminal_.UpdateStopReason(reason, detail);
    return false;
  }
  auto adc_traj = std::make_shared<apollo::planning::ADCTrajectory>();
  BuildStationaryHoldTrajectory(planning_converter_cfg_, msg_timestamp, seq_num_,
                                x, y, z, heading, adc_traj.get());
  if (reason == E2ESafetyStopReason::kNoRouting ||
      reason == E2ESafetyStopReason::kObstacle ||
      reason == E2ESafetyStopReason::kTrajectoryInvalid) {
    // A zero-speed path can still produce throttle from station error.
    auto* estop = adc_traj->mutable_estop();
    estop->set_is_estop(true);
    estop->set_reason(detail);
  }
  if (reason == E2ESafetyStopReason::kObstacle) {
    adc_traj->mutable_decision()->mutable_main_decision()->mutable_stop()
        ->set_reason_code(apollo::planning::STOP_REASON_OBSTACLE);
  } else if (reason == E2ESafetyStopReason::kDestination) {
    adc_traj->mutable_decision()->mutable_main_decision()->mutable_stop()
        ->set_reason_code(apollo::planning::STOP_REASON_DESTINATION);
  } else if (reason == E2ESafetyStopReason::kStopLine) {
    adc_traj->mutable_decision()->mutable_main_decision()->mutable_stop()
        ->set_reason_code(apollo::planning::STOP_REASON_STOP_SIGN);
  } else if (reason == E2ESafetyStopReason::kPadStop) {
    adc_traj->mutable_decision()->mutable_main_decision()->mutable_stop()
        ->set_reason_code(apollo::planning::STOP_REASON_EMERGENCY);
  }
  auto* stop_decision =
      adc_traj->mutable_decision()->mutable_main_decision()->mutable_stop();
  stop_decision->mutable_stop_point()->set_x(x);
  stop_decision->mutable_stop_point()->set_y(y);
  stop_decision->mutable_stop_point()->set_z(z);
  stop_decision->set_stop_heading(heading);
  stop_decision->set_reason(detail);
  ++seq_num_;
  planning_writer_->Write(adc_traj);
  safety_terminal_.UpdateStopReason(reason, detail);
  return true;
}
 
// A camera more than this far from the trigger frame counts as unusable: the
// model would mix images from different moments into one BEV.
static constexpr double kCamStaleSeconds = 0.15;
// Poll interval while waiting for the remaining cameras.
static constexpr double kCamSyncPollMs = 1.0;
// During the wait the cameras pass through the trigger time: after that they
// are a whole frame ahead and worse than the best pass seen so far. Break out
// on that overshoot instead of burning the rest of the timeout.
static constexpr double kCamSyncOvershootMs = 5.0;

E2EComponent::CameraSnapshotResult E2EComponent::SnapshotCameraFrames(
    const std::shared_ptr<drivers::Image> &trigger) {
  CameraSnapshotResult out;
  const auto t_start = std::chrono::steady_clock::now();
  const size_t num_cams = readers_.size();
  out.msg.assign(num_cams, nullptr);
  out.selected_dt_ms.assign(num_cams, 0.0);
  out.latest_dt_ms.assign(num_cams, 0.0);
  const double trigger_ts = trigger->measurement_time();
  // Without sync waiting there is nothing to wait for: one pass and out.
  const bool can_wait =
      enable_camera_sync_wait_ && camera_sync_wait_timeout_ms_ > 0.0;
  std::vector<std::shared_ptr<drivers::Image>> history;
  // Best pass seen so far: waiting is not monotone, so the final snapshot is
  // the one with the smallest skew, not simply the last one.
  double best_skew_ms = -1.0;
  int best_skew_index = -1;
  std::vector<std::shared_ptr<const drivers::Image>> best_msg;
  std::vector<double> best_dt_ms;
  std::vector<double> best_latest_dt_ms;
  while (true) {
    out.missing_index = -1;
    out.missing_is_stale = false;
    out.missing_skew_ms = 0.0;
    out.skew_ms = 0.0;
    out.skew_index = -1;
    ++out.polls;
    for (size_t i = 0; i < num_cams; ++i) {
      const auto t_obs0 = std::chrono::steady_clock::now();
      readers_[i]->Observe();
      // The trigger frame is processed as received. Taking whichever frame
      // sits in its queue at the end of the wait could hand the next callback
      // this frame again and plan it twice.
      if (static_cast<int>(i) == trigger_cam_index_ && trigger != nullptr) {
        out.msg[i] = trigger;
        out.selected_dt_ms[i] = 0.0;
        out.latest_dt_ms[i] = 0.0;
      } else {
        readers_[i]->GetObservedAll(&history);
        // Staggered arrivals mean the newest frame is often a whole frame off
        // the trigger, on either side; any frame still in the history is a
        // better match than "latest".
        std::shared_ptr<const drivers::Image> best;
        double best_dt = 0.0;
        std::shared_ptr<const drivers::Image> latest;
        double latest_dt = 0.0;
        for (const auto &candidate : history) {
          if (candidate == nullptr) {
            continue;
          }
          const double dt = candidate->measurement_time() - trigger_ts;
          if (latest == nullptr) {
            latest = candidate;
            latest_dt = dt;
          }
          const double abs_dt = std::fabs(dt);
          if (best == nullptr || abs_dt < std::fabs(best_dt)) {
            best = candidate;
            best_dt = dt;
          }
        }
        out.msg[i] = best;
        out.selected_dt_ms[i] = best_dt * 1000.0;
        out.latest_dt_ms[i] = latest_dt * 1000.0;
      }
      const auto t_obs1 = std::chrono::steady_clock::now();
      out.observe_ms +=
          std::chrono::duration<double, std::milli>(t_obs1 - t_obs0).count();
      if (out.msg[i] == nullptr) {
        if (out.missing_index < 0) {
          out.missing_index = static_cast<int>(i);
        }
        continue;
      }
      const double dt = std::fabs(out.msg[i]->measurement_time() - trigger_ts);
      if (dt * 1000.0 > out.skew_ms) {
        out.skew_ms = dt * 1000.0;
        out.skew_index = static_cast<int>(i);
      }
      if (dt > kCamStaleSeconds && out.missing_index < 0) {
        out.missing_index = static_cast<int>(i);
        out.missing_is_stale = true;
        out.missing_skew_ms = dt * 1000.0;
      }
    }
    out.sync_ok =
        out.missing_index < 0 && out.skew_ms <= camera_sync_tolerance_ms_;
    if (out.missing_index < 0 &&
        (best_msg.empty() || out.skew_ms < best_skew_ms)) {
      best_skew_ms = out.skew_ms;
      best_skew_index = out.skew_index;
      best_msg = out.msg;
      best_dt_ms = out.selected_dt_ms;
      best_latest_dt_ms = out.latest_dt_ms;
    }
    if (out.sync_ok || !can_wait) {
      break;
    }
    if (out.missing_index < 0 && out.polls > 1 &&
        out.skew_ms > best_skew_ms + kCamSyncOvershootMs) {
      break;  // the cameras went past the trigger frame; keep the best pass
    }
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t_start)
                                  .count();
    const double remaining_ms = camera_sync_wait_timeout_ms_ - elapsed_ms;
    if (remaining_ms <= 0.0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(
        std::min(remaining_ms, kCamSyncPollMs)));
  }
  if (!best_msg.empty() &&
      (out.missing_index >= 0 || best_skew_ms < out.skew_ms)) {
    out.msg = best_msg;
    out.selected_dt_ms = best_dt_ms;
    out.latest_dt_ms = best_latest_dt_ms;
    out.skew_ms = best_skew_ms;
    out.skew_index = best_skew_index;
    out.sync_ok = out.skew_ms <= camera_sync_tolerance_ms_;
    // The best pass had all six cameras; a later pass losing one must not turn
    // frames we already hold into a camera fault.
    out.missing_index = -1;
    out.missing_is_stale = false;
    out.missing_skew_ms = 0.0;
  }
  out.wait_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_start)
                    .count();
  return out;
}

void E2EComponent::RetainBlockingObstacle(
    double timestamp, const Eigen::Vector3d& ego_pose,
    bool stationary_pose, bool clear_evidence_allowed,
    std::vector<base::ObjectPtr>* objects) {
  if (!blocking_obstacle_) {
    return;
  }
  const Eigen::Vector2d forward(std::cos(ego_pose.z()), std::sin(ego_pose.z()));
  const Eigen::Vector2d relative =
      blocking_obstacle_->center.head<2>() - ego_pose.head<2>();
  const double blocker_radius = blocking_obstacle_->size.head<2>().norm() * 0.5;
  const bool passed = forward.dot(relative) + blocker_radius <
                      -planning_converter_cfg_.vehicle_back_edge_m - 1.0;
  const double stop_confidence =
      planning_converter_cfg_.obstacle_stop_min_confidence;
  bool seen = false;
  bool seen_with_stop_confidence = false;
  for (auto& object : *objects) {
    if (object && blocking_obstacle_->type == base::ObjectType::PEDESTRIAN &&
        object->track_id == blocking_obstacle_->track_id &&
        e2e_tracker_detail::IsPedestrianSizedCone(*object)) {
      // Publications already use the raw detection. Preserve the pedestrian
      // stop and bypass semantics only in the planner's measurement list.
      auto pedestrian = std::make_shared<base::Object>(*object);
      pedestrian->type = base::ObjectType::PEDESTRIAN;
      pedestrian->sub_type = base::ObjectSubType::PEDESTRIAN;
      object = std::move(pedestrian);
    }
    if (!object || object->type != blocking_obstacle_->type ||
        object->latest_tracked_time < timestamp - 1e-6 ||
        !(object->confidence >=
          (clear_evidence_allowed ? 0.0 : stop_confidence)) ||
        !e2e_tracker_detail::NmsBoxValid(*object)) {
      continue;
    }
    constexpr double kCenterMatchM = 1.25;
    constexpr double kMinOverlap = 0.25;
    // A long vehicle can shift beyond the center gate as its track ID changes.
    const bool match =
        object->track_id == blocking_obstacle_->track_id ||
        (object->center - blocking_obstacle_->center).head<2>().norm() <
            kCenterMatchM ||
        (object->sub_type == blocking_obstacle_->sub_type &&
         e2e_tracker_detail::BoxIou3d(*blocking_obstacle_, *object) >=
             kMinOverlap);
    if (match) {
      seen = true;
      seen_with_stop_confidence |= object->confidence >= stop_confidence;
    }
  }
  if (blocking_obstacle_stopped_pose_) {
    constexpr double kMaxPoseChangeM = 0.25;
    constexpr double kMaxHeadingChangeRad = 0.08;
    const Eigen::Vector3d change = ego_pose - *blocking_obstacle_stopped_pose_;
    if (!stationary_pose || change.head<2>().norm() > kMaxPoseChangeM ||
        std::abs(std::remainder(change.z(), 2.0 * M_PI)) > kMaxHeadingChangeRad) {
      blocking_obstacle_stopped_pose_.reset();
      obstacle_clear_evidence_ = {};
    }
  }
  if (!passed && seen_with_stop_confidence && !clear_evidence_allowed &&
      blocking_obstacle_stopped_pose_) {
    // The current box is already in the list. Keep the last trusted sighting
    // for the case where the obstacle leaves during this synchronization gap.
    obstacle_clear_evidence_ = {};
    return;
  }
  if (passed || seen_with_stop_confidence) {
    blocking_obstacle_.reset();
    blocking_obstacle_stopped_pose_.reset();
    obstacle_clear_evidence_ = {};
    return;
  }

  // A pedestrian can remain in the path through sustained detector dropout.
  // Keep the last blocker until a fresh associated measurement supersedes it.
  if (blocking_obstacle_->type == base::ObjectType::PEDESTRIAN) {
    objects->push_back(blocking_obstacle_);
    return;
  }

  if (!clear_evidence_allowed) {
    // An unsynchronized image breaks the run of observations. The stopped
    // pose at the last sighting remains valid while localization agrees.
    obstacle_clear_evidence_ = {};
  } else if (seen) {
    // A weak measurement can prolong the hold of an existing obstacle.
    blocking_obstacle_stopped_pose_ = ego_pose;
    obstacle_clear_evidence_ = {};
  } else if (blocking_obstacle_stopped_pose_) {
    constexpr int kMinClearFrames = 15;
    constexpr double kMaxClearFrameGapS = 0.6;
    auto& evidence = obstacle_clear_evidence_;
    if (evidence.frames == 0 ||
        timestamp - evidence.last_timestamp > kMaxClearFrameGapS) {
      evidence = {timestamp, timestamp, 0};
    }
    evidence.last_timestamp = timestamp;
    if (++evidence.frames >= kMinClearFrames &&
        timestamp - evidence.first_timestamp >= obstacle_stop_clear_after_s_) {
      AINFO << "Obstacle " << blocking_obstacle_->track_id
            << " cleared after " << evidence.frames
            << " synchronized frames without a matching detection";
      blocking_obstacle_.reset();
      blocking_obstacle_stopped_pose_.reset();
      obstacle_clear_evidence_ = {};
      return;
    }
  }
  objects->push_back(blocking_obstacle_);
}

 bool E2EComponent::OnReceiveImage(
     const std::shared_ptr<drivers::Image> &msg) {
   const auto module_t0 = std::chrono::steady_clock::now();
   const double msg_timestamp = msg->measurement_time() + timestamp_offset_;
 
  FillSubTiming fill_sub;
  double observe_ms = 0.0;

  struct InputSnapshot {
    apollo::routing::RoutingResponse routing;
    planning::PadMessage pad_message;
    localization::LocalizationEstimate localization;
    canbus::Chassis chassis;
  };
  InputSnapshot snap;
  bool has_routing = false;
  bool has_pad_message = false;
  bool localization_aligned = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    has_routing = has_routing_response_;
    if (has_routing) {
      snap.routing.CopyFrom(routing_response_);
    }
    if (has_pad_message_) {
      snap.pad_message.CopyFrom(pad_message_);
      has_pad_message = true;
    }
    snap.localization.CopyFrom(localization_);
    // The JPEG decode path can lag the localization stream by several hundred
    // milliseconds. Pair the pose with the image time instead of using
    // whichever pose arrived last.
    if (msg_timestamp > 0.0) {
      const localization::LocalizationEstimate* best = nullptr;
      double best_diff = 0.2;
      for (const auto& candidate : localization_buffer_) {
        const double candidate_ts = candidate.has_header()
                                        ? candidate.header().timestamp_sec()
                                        : 0.0;
        if (candidate_ts <= 0.0) {
          continue;
        }
        const double diff = std::fabs(candidate_ts - msg_timestamp);
        if (diff < best_diff) {
          best_diff = diff;
          best = &candidate;
        }
      }
      if (best != nullptr) {
        snap.localization.CopyFrom(*best);
        localization_aligned = true;
      }
    }
    snap.chassis.CopyFrom(chassis_);
  }

  if (msg_timestamp > 0.0) {
    if (last_processed_image_timestamp_ > 0.0 &&
        msg_timestamp <= last_processed_image_timestamp_ + 1e-6) {
      ADEBUG << "Skip non-monotonic/duplicate camera timestamp "
             << msg_timestamp << " after " << last_processed_image_timestamp_;
      return true;
    }
    if (!localization_aligned) {
      return HandleTransientCameraFault(
          "image timestamp has no localization sample within 0.2 s",
          msg_timestamp, E2ESafetyStopReason::kLocalizationInvalid,
          &cam_miss_streak_);
    }
    last_processed_image_timestamp_ = msg_timestamp;
  }

  // Step1: Observe + snapshot on main thread (Cyber readers are not thread-safe).
  // With camera sync waiting on, this also blocks until the other five
  // cameras have caught up with the trigger frame (or the timeout expires).
  const CameraSnapshotResult cam_snap = SnapshotCameraFrames(msg);
  const auto &snapshots = cam_snap.msg;
  const int missing_cam_index = cam_snap.missing_index;
  // Largest |measurement_time| offset of any camera from the trigger image.
  const double cam_skew_ms = cam_snap.skew_ms;
  const int cam_skew_index = cam_snap.skew_index;
  observe_ms += cam_snap.observe_ms;
  const double cam_sync_wait_ms = cam_snap.wait_ms;
  if (missing_cam_index >= 0) {
    cam_fill_fail_streak_ = 0;
    std::ostringstream oss;
    if (cam_snap.missing_is_stale) {
      AWARN_EVERY(100) << "Camera " << missing_cam_index << " is stale by "
                       << cam_snap.missing_skew_ms / 1000.0 << " s";
      oss << "stale camera_index=" << missing_cam_index
          << " skew_ms=" << cam_snap.missing_skew_ms;
    } else {
      oss << "GetLatestObserved=null camera_index=" << missing_cam_index;
    }
    return HandleTransientCameraFault(oss.str(), msg_timestamp,
                                      E2ESafetyStopReason::kCameraMissing,
                                      &cam_miss_streak_);
  }
  cam_miss_streak_ = 0;

  // Step2: Parallel JPEG decode + undistort + resize (independent per camera).
  const size_t num_cams = readers_.size();
  std::vector<FillSubTiming> per_cam_timing(num_cams);
  std::vector<std::future<bool>> fill_futures;
  fill_futures.reserve(num_cams);
  for (size_t i = 0; i < num_cams; ++i) {
    fill_futures.push_back(std::async(
        std::launch::async,
        [&, i]() -> bool {
          return FillDataProviderFromDriversImage(
              *snapshots[i], image_height_, image_width_,
              frame_ptr_->data_provider[i].get(), static_cast<int>(i),
              &per_cam_timing[i]);
        }));
  }
  for (size_t i = 0; i < num_cams; ++i) {
    if (!fill_futures[i].get()) {
      std::ostringstream oss;
      oss << "FillDataProviderFromDriversImage failed cam_index=" << i
          << " encoding=" << snapshots[i]->encoding();
      AERROR << oss.str();
      cam_miss_streak_ = 0;
      return HandleTransientCameraFault(oss.str(), msg_timestamp,
                                        E2ESafetyStopReason::kCameraFillFailed,
                                        &cam_fill_fail_streak_);
    }
    fill_sub.decode_ms =
        std::max(fill_sub.decode_ms, per_cam_timing[i].decode_ms);
    fill_sub.undistort_ms =
        std::max(fill_sub.undistort_ms, per_cam_timing[i].undistort_ms);
    fill_sub.resize_ms =
        std::max(fill_sub.resize_ms, per_cam_timing[i].resize_ms);
    fill_sub.fill_data_ms =
        std::max(fill_sub.fill_data_ms, per_cam_timing[i].fill_data_ms);
  }
  cam_fill_fail_streak_ = 0;
  const auto t_after_fill = std::chrono::steady_clock::now();

  frame_ptr_->timestamp = msg_timestamp;
  ++frame_ptr_->frame_id;

  E2EOfflineVisInput vis_input;
  const E2EOfflineVisInput *vis_ptr = nullptr;
  if (online_save_vis_) {
    const auto& spec = model_input_spec_;
    std::vector<cv::Mat> display_bgr;
    if (E2ETrainingStyleVisualizer::BuildDisplayBgrFromCameraFrame(
            frame_ptr_.get(), spec.resize_w, spec.resize_h, spec.crop_x,
            spec.crop_y, spec.crop_w, spec.crop_h, &display_bgr)) {
      vis_input.save_visualization = true;
      vis_input.output_dir = online_vis_root_;
      vis_input.frame_index = static_cast<int>(frame_ptr_->frame_id);
      vis_input.display_bgr = std::move(display_bgr);
      vis_input.ego_traj_use_cumulative = ego_traj_cumulative_;
      vis_ptr = &vis_input;
    } else {
      AWARN << "online_save_visualization: BuildDisplayBgrFromCameraFrame failed, "
               "skip vis for this frame.";
    }
  }

  if (!IsFiniteLocalizationPose(snap.localization)) {
    safety_terminal_.ReportNanOnce("localization_pose",
                                   "non-finite pose before Plan()");
    PublishDegradedHoldStopTrajectory(
        msg_timestamp, "localization pose non-finite",
        E2ESafetyStopReason::kLocalizationInvalid);
    return true;
  }

  {
    // Reverse gear is not in these bags. A vehicle moving opposite to its
    // heading is backing up, and the forward-only model must not publish a
    // forward path for it.
    const auto &pose = snap.localization.pose();
    double hx = 0.0;
    double hy = 0.0;
    double hz = 0.0;
    double heading = 0.0;
    double vpar = 0.0;
    if (pose.has_linear_velocity() &&
        ExtractEgoPoseWorld(snap.localization, &hx, &hy, &hz, &heading)) {
      vpar = pose.linear_velocity().x() * std::cos(heading) +
             pose.linear_velocity().y() * std::sin(heading);
    }
    if (!reversing_) {
      if (vpar < -0.15) {
        if (++reverse_hits_ >= 2) {
          reversing_ = true;
          reverse_hits_ = 0;
        }
      } else {
        reverse_hits_ = 0;
      }
    } else if (vpar > -0.05) {
      reversing_ = false;
      reverse_hits_ = 0;
    }
    if (reversing_) {
      AINFO_EVERY(20) << "[E2E_SAFETY] vehicle reversing, vpar=" << vpar;
    }
  }

  E2EObservation observation;
  observation.frame = frame_ptr_.get();
  if (has_routing) {
    observation.routing =
        std::make_shared<apollo::routing::RoutingResponse>(snap.routing);
  }
  observation.localization =
      std::make_shared<localization::LocalizationEstimate>(snap.localization);
  observation.chassis = std::make_shared<canbus::Chassis>(snap.chassis);
  observation.vis = vis_ptr;
  scene_guard_.Update(observation.routing.get(), *observation.localization,
                      observation.chassis.get(), output_.ActiveLaneManeuver(),
                      has_pad_message ? &snap.pad_message : nullptr);
  if (scene_guard_.RouteChanged()) {
    output_.ResetLaneManeuver();
  }
  observation.command = scene_guard_.DrivingCommand();
  E2EPlanOutput model_output;
  if (!planner_ptr_->Step(observation, &model_output)) {
    AERROR << "E2E planner step failed";
    PublishDegradedHoldStopTrajectory(msg_timestamp, "planner step failed",
                                      E2ESafetyStopReason::kPlannerFailed);
    return true;
  }
  if (!ValidE2EPlanOutput(model_output)) {
    PublishDegradedHoldStopTrajectory(msg_timestamp, "invalid planner result",
                                      E2ESafetyStopReason::kTrajectoryInvalid);
    return true;
  }
  // Temporary bridge for existing tracking/conversion helpers. The planner
  // returns decoded data explicitly; it never mutates this runtime frame.
  frame_ptr_->detected_objects = std::move(model_output.objects);
  frame_ptr_->trajectory.Swap(&model_output.ego_plan);
  frame_ptr_->ego_waypoints_are_absolute = true;
  const auto t_after_plan = std::chrono::steady_clock::now();

  // The planner owns preprocessing, temporal state, inference, and decode.
  // Keep the runtime timing around the single planner boundary rather than
  // pretending that model-specific packing is a shared input stage.
  const PlanTimingInfo &plan_timing = model_output.timing;

  // Two different poses are needed here.
  //  - The plan must be anchored at the vehicle reference pose that
  //    localization and control use. The TF sensor pose is the lidar mount,
  //    about 0.85 m ahead and ~1.5 m above the reference on this vehicle, so
  //    using it would shift the whole plan forward.
  //  - Detections come out of the model in the lidar/sensor frame (the same
  //    frame k_data_ was calibrated for), so their world position must use the
  //    sensor pose. Using the reference pose for both publishes every obstacle
  //    ~1.7 m away from where the cameras saw it (mostly in z).
  Eigen::Affine3d lidar2world_trans = Eigen::Affine3d::Identity();  // plan
  Eigen::Affine3d sensor2world_trans = Eigen::Affine3d::Identity();  // objects
  bool has_ego_pose = false;
  bool has_sensor_pose = false;
  double pose_x = 0.0;
  double pose_y = 0.0;
  double pose_z = 0.0;
  double pose_heading = 0.0;
  if (ExtractEgoPoseWorld(snap.localization, &pose_x, &pose_y, &pose_z,
                          &pose_heading)) {
    ExtrapolateEgoPoseToTime(snap.localization, msg_timestamp, &pose_x,
                             &pose_y, &pose_heading);
    lidar2world_trans = Eigen::Translation3d(pose_x, pose_y, pose_z) *
                        Eigen::AngleAxisd(pose_heading, Eigen::Vector3d::UnitZ());
    has_ego_pose = true;
  }
  // transform_wrapper retries the static sensor->novatel query on every
  // GetSensor2worldTrans call and blocks for obs_tf2_buff_size (10 ms) when the
  // transform is absent, so a record without /tf_static pays that wait on
  // every frame. While the lookup is failing, retry at most once per second
  // and otherwise reuse the cached reference-relative mount offset, which is
  // static and therefore still correct.
  constexpr double kSensorPoseRetryMinS = 1.0;
  constexpr double kSensorPoseRetryMaxS = 8.0;
  bool sensor_pose_retry_due = false;
  bool cached_sensor_offset_ready = false;
  Eigen::Affine3d cached_sensor_offset = Eigen::Affine3d::Identity();
  {
    std::lock_guard<std::mutex> lock(sensor_pose_mutex_);
    sensor_pose_retry_due =
        !sensor_pose_attempt_failed_ || last_sensor_pose_attempt_s_ < 0.0 ||
        msg_timestamp - last_sensor_pose_attempt_s_ >=
            sensor_pose_retry_interval_s_;
    if (sensor_pose_retry_due) {
      last_sensor_pose_attempt_s_ = msg_timestamp;
    }
    cached_sensor_offset_ready = has_sensor_pose_offset_;
    cached_sensor_offset = sensor_from_reference_;
  }
  if (sensor_pose_retry_due) {
    has_sensor_pose = trans_wrapper_->GetSensor2worldTrans(
        msg_timestamp, &sensor2world_trans);
    if (has_sensor_pose && has_ego_pose) {
      const Eigen::Affine3d offset = lidar2world_trans.inverse() *
                                     sensor2world_trans;
      {
        std::lock_guard<std::mutex> lock(sensor_pose_mutex_);
        sensor_from_reference_ = offset;
        has_sensor_pose_offset_ = true;
        sensor_pose_attempt_failed_ = false;
        sensor_pose_retry_interval_s_ = kSensorPoseRetryMinS;
      }
      if (!sensor_pose_offset_logged_.exchange(true)) {
        const Eigen::Quaterniond q(offset.linear());
        AINFO << "[E2E_POSE] reference->sensor offset cached: t=("
              << offset.translation().x() << ", "
              << offset.translation().y() << ", "
              << offset.translation().z() << ") q=(" << q.w() << ", "
              << q.x() << ", " << q.y() << ", " << q.z() << ")";
      }
    } else {
      // Each failed lookup blocks for obs_tf2_buff_size, so back off instead
      // of paying that wait on every frame of a bag without the transform.
      std::lock_guard<std::mutex> lock(sensor_pose_mutex_);
      sensor_pose_attempt_failed_ = true;
      sensor_pose_retry_interval_s_ =
          std::min(sensor_pose_retry_interval_s_ * 2.0, kSensorPoseRetryMaxS);
    }
  }
  if (!has_sensor_pose && has_ego_pose && cached_sensor_offset_ready) {
    sensor2world_trans = lidar2world_trans * cached_sensor_offset;
    has_sensor_pose = true;
  }
  if (!has_ego_pose) {
    if (!has_sensor_pose) {
      const std::string err_str = absl::StrCat(
          "failed to get camera to world pose, ts: ", msg_timestamp,
          " camera_name: ", msg->frame_id());
      AERROR << err_str;
      PublishDegradedHoldStopTrajectory(
          msg_timestamp, err_str, E2ESafetyStopReason::kLocalizationInvalid);
      return true;
    }
    // Localization unusable: degrade to the sensor pose for the plan too.
    lidar2world_trans = sensor2world_trans;
  }
  if (has_ego_pose && has_sensor_pose) {
    const double sensor_offset_m =
        (sensor2world_trans.translation() - lidar2world_trans.translation())
            .norm();
    if (sensor_offset_m > 0.3) {
      AINFO_EVERY(500) << "[E2E_POSE] plan anchored at the localization pose; "
                          "sensor pose differs by "
                       << sensor_offset_m << " m";
    }
  }
  if (!has_sensor_pose) {
    // Without TF there is no calibrated sensor pose; the reference pose is
    // wrong by the mount offset but still better than publishing nothing.
    if (!sensor_pose_missing_logged_.exchange(true)) {
      AERROR << "sensor pose unavailable, detections use the reference pose";
    }
  }

  ResampleAgentFutures(&frame_ptr_->detected_objects,
                       model_output.agent_future_points,
                       model_output.agent_future_dt_s, prediction_points_,
                       prediction_dt_);
  // The decoder returns objects in x-forward/y-left axes centred on the
  // sensor (ModelToApollo), whatever axes the profile gives the sensor frame:
  // nuscenes_occ's LIDAR_TOP is x-right/y-forward, so applying its rotation
  // would turn every obstacle by 90 degrees.  Use the sensor position with
  // the ego heading, which is the frame the decoder output is expressed in.
  Eigen::Affine3d objects2world = lidar2world_trans;
  if (has_sensor_pose) {
    objects2world = sensor2world_trans;
    if (has_ego_pose) {
      objects2world.linear() = lidar2world_trans.linear();
    }
  }
  CameraToWorldCoor(objects2world, &frame_ptr_->detected_objects);
  // Keep the full measurement list for planning. A confirmed obstacle may
  // persist through a short detection gap, bounded by the tracker's coast TTL.
  object_tracker_.Update(msg_timestamp, &frame_ptr_->detected_objects,
                         blocking_obstacle_.get(),
                         planning_converter_cfg_.obstacle_stop_min_confidence);
  std::vector<base::ObjectPtr> publish_objects =
      frame_ptr_->detected_objects;
  E2ENmsStats nms_stats;
  E2ENmsOptions nms_options;
  nms_options.enabled = publish_nms_enabled_;
  // Only pointer entries are removed, so the shared objects keep their ids.
  ApplyClassAwareNms(&publish_objects, nms_options, &nms_stats);
  const auto measurement_count = publish_objects.size();
  object_tracker_.AppendCoasted(msg_timestamp, &publish_objects);
  frame_ptr_->detected_objects.insert(frame_ptr_->detected_objects.end(),
      publish_objects.begin() + measurement_count, publish_objects.end());
  if (const char *track_dump = std::getenv("APOLLO_E2E_TRACK_DUMP");
      track_dump != nullptr && track_dump[0] != '\0' && track_dump[0] != '0') {
    const std::string track_dump_path =
        (std::string(track_dump) == "1")
            ? std::string("e2e_log/e2e_track_dump.jsonl")
            : std::string(track_dump);
    const auto &track_stats = object_tracker_.last_stats();
    std::ostringstream line;
    line << "{\"tag\":\"track\",\"ts\":" << std::fixed << std::setprecision(6)
         << msg_timestamp << ",\"det\":" << track_stats.detections
         << ",\"matched\":" << track_stats.matched
         << ",\"births\":" << track_stats.births
         << ",\"untracked\":" << track_stats.untracked
         << ",\"expired\":" << track_stats.expired
         << ",\"coasting\":" << track_stats.coasting
         << ",\"coasted\":" << track_stats.emitted_coasted
         << ",\"nms_in\":" << nms_stats.input
         << ",\"nms_out\":" << nms_stats.output
         << ",\"nms_suppressed\":" << nms_stats.suppressed
         << ",\"coast_dups\":" << track_stats.coast_duplicates
         << ",\"kalman_rejected\":" << track_stats.kalman_rejected
         << ",\"vel_override\":" << track_stats.velocity_overrides
         << ",\"reset\":" << (track_stats.reset ? 1 : 0)
         << ",\"dup_ts\":" << (track_stats.duplicate_timestamp ? 1 : 0)
         << ",\"tracks\":" << object_tracker_.num_tracks() << ",\"objs\":[";
    for (size_t i = 0; i < publish_objects.size(); ++i) {
      const auto &obj = publish_objects[i];
      if (i > 0) {
        line << ",";
      }
      if (obj == nullptr) {
        line << "null";
        continue;
      }
      line << "{\"id\":" << obj->track_id
           << ",\"type\":" << static_cast<int>(obj->type)
           << ",\"sub\":" << static_cast<int>(obj->sub_type)
           << ",\"x\":" << obj->center.x()
           << ",\"y\":" << obj->center.y()
           << ",\"z\":" << obj->center.z()
           << ",\"sx\":" << obj->size.x()
           << ",\"sy\":" << obj->size.y()
           << ",\"sz\":" << obj->size.z()
           << ",\"theta\":" << obj->theta
           << ",\"conf\":" << obj->confidence
           << ",\"motion_state\":" << static_cast<int>(obj->motion_state)
           << ",\"coast\":" << ((obj->latest_tracked_time <
                                  msg_timestamp - 1e-6) ? 1 : 0)
           << "}";
    }
    line << "]}";
    AppendModulePerfLine(track_dump_path, line.str());
  }

  std::shared_ptr<PerceptionObstacles> perception_message(new (std::nothrow)
                                                       PerceptionObstacles);
  std::shared_ptr<prediction::PredictionObstacles> prediction_message(new (std::nothrow)
                                                       prediction::PredictionObstacles);
  const uint32_t frame_seq = seq_num_;
  if (MakePerceptionProtobufMsg(msg_timestamp, frame_seq, publish_objects,
                      perception_message.get(), prediction_message.get()) != cyber::SUCC) {
    AERROR << "MakeProtobufMsg failed ts: " << msg_timestamp;
    PublishDegradedHoldStopTrajectory(msg_timestamp, "perception protobuf failed",
                                      E2ESafetyStopReason::kLocalizationInvalid);
    return true;
  }

  perception_writer_->Write(perception_message);
  prediction_writer_->Write(prediction_message);

  if (scene_guard_.ShouldStopForPad()) {
    output_.ResetLaneManeuver();
    PublishDegradedHoldStopTrajectory(
        msg_timestamp, "PadMessage::STOP", E2ESafetyStopReason::kPadStop);
    return true;
  }

  if (reversing_) {
    output_.ResetLaneManeuver();
    // Perception still runs while backing up; only the forward plan is
    // replaced by a hold-stop.
    PublishDegradedHoldStopTrajectory(msg_timestamp, "vehicle reversing",
                                      E2ESafetyStopReason::kReverse);
  } else if (scene_guard_.ShouldStopForNoRouting()) {
    output_.ResetLaneManeuver();
    PublishDegradedHoldStopTrajectory(
        msg_timestamp, "waiting for a route that matches the vehicle pose",
        E2ESafetyStopReason::kNoRouting);
  } else if (!enable_postprocessing_) {
    auto adc_traj = std::make_shared<apollo::planning::ADCTrajectory>();
    if (!has_ego_pose ||
        !output_.Build(observation, model_output.command, pose_heading,
                       snap.chassis.speed_mps(), lidar2world_trans,
                       msg_timestamp, frame_seq, adc_traj.get()) ||
        TrajectoryHasNonFinite(*adc_traj)) {
      PublishDegradedHoldStopTrajectory(
          msg_timestamp, "invalid model trajectory without postprocessing",
          E2ESafetyStopReason::kTrajectoryInvalid);
      return true;
    }
    safety_terminal_.UpdateStopReason(E2ESafetyStopReason::kNone, "");
    planning_writer_->Write(adc_traj);
    ++seq_num_;
  } else {
    const int n_ego_pts = frame_ptr_->trajectory.trajectory_point_size();
    double ego_heading = 0.0;
    double ego_speed = 0.0;
    if (snap.localization.has_pose()) {
      if (!ExtractPoseHeading(snap.localization.pose(), &ego_heading)) {
        ego_heading = 0.0;
      }
      if (snap.localization.pose().has_linear_velocity()) {
        double vx = snap.localization.pose().linear_velocity().x();
        double vy = snap.localization.pose().linear_velocity().y();
        ego_speed = std::sqrt(vx * vx + vy * vy);
      }
    }
    if (snap.chassis.has_speed_mps()) {
      ego_speed =
          std::max(ego_speed, static_cast<double>(snap.chassis.speed_mps()));
    }

    for (int i = 0; i < n_ego_pts; ++i) {
      const auto &pp = frame_ptr_->trajectory.trajectory_point(i).path_point();
      if (!std::isfinite(pp.x()) || !std::isfinite(pp.y())) {
        safety_terminal_.ReportNanOnce(
            "model_ego_trajectory",
            absl::StrCat("non-finite delta at point index ", i));
        break;
      }
    }

    const auto* route_lanes = scene_guard_.ActiveRouteLanes();
    DestinationStopConstraint destination_stop;
    const DestinationStopConstraint* destination = nullptr;
    if (enable_destination_stop_ && route_lanes != nullptr) {
      const double remaining = scene_guard_.DistanceToDestinationMeters();
      if (std::isfinite(remaining)) {
        destination_stop.distance_m = std::max(0.0, remaining);
        destination_stop.max_deceleration_mps2 =
            destination_stop_max_decel_mps2_;
        destination = &destination_stop;
      }
    }

    const Eigen::Vector3d ego_pose(lidar2world_trans.translation().x(),
                                   lidar2world_trans.translation().y(),
                                   ego_heading);
    const bool stationary_pose =
        msg_timestamp > 0.0 && has_ego_pose && localization_aligned &&
        snap.chassis.has_speed_mps() && std::abs(snap.chassis.speed_mps()) < 0.1 &&
        ego_speed < 0.1;
    const bool stopped_with_synced_observation =
        stationary_pose && has_sensor_pose && cam_snap.sync_ok;
    const bool clear_evidence_allowed =
        obstacle_stop_clear_after_s_ > 0.0 && stopped_with_synced_observation;
    RetainBlockingObstacle(msg_timestamp, ego_pose, stationary_pose,
                           clear_evidence_allowed, &frame_ptr_->detected_objects);

    PlanningObstacleStop obstacle_stop;
    const auto lane_change =
        scene_guard_.GetRouteLaneChange(output_.ActiveLaneManeuver());
    hdmap::RouteSegments bypass_passage;
    if (!lane_change && output_.ObstacleBypassEnabled()) {
      bypass_passage = scene_guard_.ObstacleBypassPassage();
    }
    const auto& maneuver_passage =
        lane_change ? lane_change->source : bypass_passage;
    std::vector<base::ObjectPtr> bypass_occupancy;
    if (!maneuver_passage.empty()) {
      bypass_occupancy = frame_ptr_->detected_objects;
      object_tracker_.AppendCoasted(msg_timestamp, &bypass_occupancy,
                                    /*for_bypass=*/true);
    }
    auto adc_traj = std::make_shared<apollo::planning::ADCTrajectory>();
    const bool built = output_.BuildWithRoute(
        observation, model_output.command, ego_heading, ego_speed,
        lidar2world_trans, msg_timestamp, frame_seq, adc_traj.get(), route_lanes,
        destination, scene_guard_.RouteDepartureDistanceMeters(),
        &scene_guard_.RouteCurve(), &obstacle_stop,
        maneuver_passage.empty() ? nullptr : &maneuver_passage.front(),
        &bypass_occupancy, lane_change, &bypass_passage);
    // A weak box can interrupt a bypass while it is observed. Only latch
    // detections that meet the normal stopping confidence threshold.
    if (!blocking_obstacle_ && obstacle_stop.obstacle &&
        obstacle_stop.obstacle->confidence >=
            planning_converter_cfg_.obstacle_stop_min_confidence &&
        obstacle_stop.obstacle->latest_tracked_time >= msg_timestamp - 1e-6) {
      blocking_obstacle_ = obstacle_stop.obstacle;
      if (clear_evidence_allowed) {
        blocking_obstacle_stopped_pose_ = ego_pose;
      }
    }
    if (stopped_with_synced_observation && obstacle_stop.obstacle &&
        blocking_obstacle_) {
      scene_guard_.UpdateObstacleHold(true);
    }
    if (!built) {
      if (obstacle_stop.obstacle) {
        PublishDegradedHoldStopTrajectory(
            msg_timestamp, "insufficient braking distance to obstacle",
            E2ESafetyStopReason::kObstacle);
        return true;
      }
      if (destination != nullptr &&
          destination->distance_m <= destination_stop_hold_distance_m_) {
        PublishDegradedHoldStopTrajectory(
            msg_timestamp, "reached route endpoint",
            E2ESafetyStopReason::kDestination);
        return true;
      }
      AERROR << "E2E output plugin failed";
      PublishDegradedHoldStopTrajectory(msg_timestamp,
          "trajectory build failed or braking distance infeasible",
          E2ESafetyStopReason::kTrajectoryInvalid);
      return true;
    }

    E2ESafetyStopReason stop_reason = E2ESafetyStopReason::kNone;
    std::string stop_detail;
    if (enable_off_map_stop_ && scene_guard_.ShouldStopForOffMap()) {
      stop_reason = E2ESafetyStopReason::kOffMap;
      stop_detail = scene_guard_.OffMapStopReason();
    } else if (scene_guard_.ShouldStopForStopLine()) {
      stop_reason = E2ESafetyStopReason::kStopLine;
      stop_detail = absl::StrCat(
          "distance_to_stop_line_m=", scene_guard_.DistanceToStopLineMeters());
    } else if (enable_destination_stop_ &&
               scene_guard_.ShouldStopForDestination()) {
      stop_reason = E2ESafetyStopReason::kDestination;
      stop_detail =
          absl::StrCat("distance_to_dest_m=",
                       scene_guard_.DistanceToDestinationMeters());
    } else if (obstacle_stop.obstacle) {
      stop_reason = E2ESafetyStopReason::kObstacle;
      stop_detail = absl::StrCat("distance_to_stop_m=", obstacle_stop.distance_m,
                                 " track_id=", obstacle_stop.obstacle->track_id);
      if (obstacle_stop.distance_m <= 1e-6) {
        adc_traj->mutable_estop()->set_is_estop(true);
        adc_traj->mutable_estop()->set_reason("obstacle inside stop buffer");
      }
    }

    if (stop_reason != E2ESafetyStopReason::kNone) {
      auto* stop_decision =
          adc_traj->mutable_decision()->mutable_main_decision()->mutable_stop();
      if (stop_reason == E2ESafetyStopReason::kDestination) {
        stop_decision->set_reason_code(
            apollo::planning::STOP_REASON_DESTINATION);
      } else if (stop_reason == E2ESafetyStopReason::kStopLine) {
        stop_decision->set_reason_code(
            apollo::planning::STOP_REASON_STOP_SIGN);
      } else if (stop_reason == E2ESafetyStopReason::kObstacle) {
        stop_decision->set_reason_code(apollo::planning::STOP_REASON_OBSTACLE);
      }
      if (stop_reason == E2ESafetyStopReason::kDestination) {
        const double dist_to_dest = scene_guard_.DistanceToDestinationMeters();
        ApplyDestinationStopProfile(adc_traj.get(), dist_to_dest,
                                    destination_stop_hold_distance_m_,
                                    destination_stop_max_decel_mps2_);
      } else if (stop_reason == E2ESafetyStopReason::kStopLine) {
        ApplyDestinationStopProfile(adc_traj.get(),
                                    scene_guard_.DistanceToStopLineMeters(),
                                    stop_line_hold_distance_m_,
                                    destination_stop_max_decel_mps2_);
      } else if (stop_reason == E2ESafetyStopReason::kOffMap) {
        ApplyImmediateHoldStopProfile(adc_traj.get());
      }
      if (adc_traj->trajectory_point_size() > 0) {
        const auto& stop_point = adc_traj->trajectory_point().rbegin()->path_point();
        stop_decision->mutable_stop_point()->set_x(stop_point.x());
        stop_decision->mutable_stop_point()->set_y(stop_point.y());
        stop_decision->mutable_stop_point()->set_z(stop_point.z());
        stop_decision->set_stop_heading(stop_point.theta());
      }
    }

    if (TrajectoryHasNonFinite(*adc_traj)) {
      safety_terminal_.ReportNanOnce("planning_trajectory",
                                     "non-finite value after Convert/stop");
      ApplyImmediateHoldStopProfile(adc_traj.get());
    } else if (stopped_with_synced_observation && !blocking_obstacle_ &&
               stop_reason == E2ESafetyStopReason::kNone &&
               output_.ActiveLaneManeuver() == nullptr) {
      // Check the final plan as well as obstacle retention. A re-observation
      // may clear the retained pointer and stop the converter in one frame.
      scene_guard_.UpdateObstacleHold(false);
    }

    safety_terminal_.UpdateStopReason(stop_reason, stop_detail);
    planning_writer_->Write(adc_traj);
    ++seq_num_;
  }
  frame_ptr_->trajectory.Clear();
  const auto t_after_others = std::chrono::steady_clock::now();

  if (enable_perf_log_) {
    const double total_ms =
        std::chrono::duration<double, std::milli>(t_after_others - module_t0).count();
    const double fill_ms =
        std::chrono::duration<double, std::milli>(t_after_fill - module_t0).count();
    const double plan_ms =
        std::chrono::duration<double, std::milli>(t_after_plan - t_after_fill).count();
    const double others_ms =
        std::chrono::duration<double, std::milli>(t_after_others - t_after_plan).count();
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(3)
       << "frame_id=" << frame_ptr_->frame_id
       << " ts=" << std::setprecision(6) << frame_ptr_->timestamp
       << std::setprecision(3)
       << " total_ms=" << total_ms
       << " fill_ms=" << fill_ms
       << " cam_skew_ms=" << cam_skew_ms
       << " cam_skew_idx=" << cam_skew_index
       << " cam_sync_wait_ms=" << cam_sync_wait_ms
       << " cam_sync_ok=" << (cam_snap.sync_ok ? 1 : 0)
       << " cam_sync_polls=" << cam_snap.polls
       << " cam_dt_ms=[";
    for (size_t i = 0; i < cam_snap.selected_dt_ms.size(); ++i) {
      ss << (i == 0 ? "" : ",") << cam_snap.selected_dt_ms[i];
    }
    ss << "] cam_latest_dt_ms=[";
    for (size_t i = 0; i < cam_snap.latest_dt_ms.size(); ++i) {
      ss << (i == 0 ? "" : ",") << cam_snap.latest_dt_ms[i];
    }
    ss << "]"
       << " [observe=" << observe_ms
       << " decode=" << fill_sub.decode_ms
       << " undistort=" << fill_sub.undistort_ms
       << " resize=" << fill_sub.resize_ms
       << " fill_data=" << fill_sub.fill_data_ms << "]"
       << " plan_ms=" << plan_ms
       << " [preprocess=" << plan_timing.preprocess_ms
       << " infer=" << plan_timing.infer_ms
       << " postprocess=" << plan_timing.postprocess_ms << "]"
       << " detail_image_wall=" << plan_timing.image_pack_wall_ms
       << " detail_image_gpu=" << plan_timing.image_pack_gpu_ms
       << " detail_meta=" << plan_timing.metadata_pack_wall_ms
       << " detail_enqueue=" << plan_timing.engine_enqueue_wall_ms
       << " detail_gpu_wait=" << plan_timing.gpu_completion_wait_ms
       << " detail_gpu_span=" << plan_timing.inference_gpu_span_ms
       << " detail_output_fetch=" << plan_timing.output_fetch_wall_ms
       << " detail_decode=" << plan_timing.decode_wall_ms
       << " others_ms=" << others_ms;
    AppendModulePerfLine(module_perf_log_path_, ss.str());
  }
  return true;
}
 
 }  // namespace camera
 }  // namespace perception
 }  // namespace apollo
