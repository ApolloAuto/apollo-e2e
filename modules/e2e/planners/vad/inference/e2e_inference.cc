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
#include "modules/e2e/planners/vad/inference/e2e_inference.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <future>
#include <mutex>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <string>

#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/perception/common/base/common.h"
#include "modules/perception/common/camera/common/util.h"
#include "modules/perception/common/util.h"
#if USE_GPU == 1
#include "modules/e2e/planners/common/image_preprocess_gpu.h"
#endif

namespace apollo {
namespace perception {
namespace camera {

bool E2EPlanner::Init(const E2EInitOptions &options,
                      const E2ERuntimeOptions &runtime) {
  if (!E2E::Init(options) || !InitProjection()) {
    return false;
  }
#if USE_GPU == 1
  const auto event_status = cudaEventCreateWithFlags(
      &inference_done_, cudaEventBlockingSync | cudaEventDisableTiming);
  if (event_status != cudaSuccess) {
    AERROR << "Cannot initialize inference completion event: "
           << cudaGetErrorString(event_status);
    return false;
  }
  const char *gpu_timing_env = std::getenv("APOLLO_E2E_GPU_TIMING");
  gpu_timing_enabled_ = gpu_timing_env != nullptr && gpu_timing_env[0] != '\0' &&
                        gpu_timing_env[0] != '0';
  if (gpu_timing_enabled_) {
    const auto start_status = cudaEventCreate(&image_preprocess_start_);
    const auto stop_status = cudaEventCreate(&image_preprocess_stop_);
    if (start_status != cudaSuccess || stop_status != cudaSuccess ||
        cudaEventCreate(&inference_start_) != cudaSuccess ||
        cudaEventCreate(&inference_stop_) != cudaSuccess) {
      AERROR << "Cannot initialize GPU timing events";
      return false;
    }
  }
#endif
  ConfigureLogPaths(runtime.debug_stats_log_path, runtime.io_dump_default_path);
  enable_debug_log_ = runtime.enable_debug_log;
  ConfigureRoutingDebugLog(runtime.enable_routing_debug_log,
                           runtime.routing_debug_log_path);
  turn_heading_diff_thr_deg_ = runtime.turn_heading_diff_thr_deg;
  turn_heading_lookahead_m_ = runtime.turn_heading_lookahead_m;
  SetOffMapGuardParams(runtime.enable_off_map_stop,
                       runtime.off_map_lane_boundary_margin_m,
                       runtime.off_map_hdmap_search_radius_m);
  SetNoRoutingHoldStopEnabled(runtime.enable_no_routing_hold_stop);
  return true;
}

bool E2EPlanner::Step(const E2EObservation &observation,
                      E2EPlanOutput *output) {
  if (output == nullptr) return false;
  *output = E2EPlanOutput();
  if (observation.frame == nullptr || observation.localization == nullptr) {
    InvalidateTemporalState();
    return false;
  }
  // Keep legacy tensor/decode helpers internal. No decoded result is written
  // through the caller's camera frame, and no runtime stage can advance the
  // can_bus pose independently of the BEV step.
  CameraFrame decoded;
  decoded.frame_id = observation.frame->frame_id;
  decoded.timestamp = observation.frame->timestamp;
  decoded.data_provider = observation.frame->data_provider;
  E2EObservation input = observation;
  input.frame = &decoded;
  const auto pack_start = std::chrono::steady_clock::now();
  if (!PackInputs(input)) {
    InvalidateTemporalState();
    return false;
  }
  const auto pack_end = std::chrono::steady_clock::now();
  if (!Infer(input, output)) {
    // Packing stages a can_bus pose. If execution fails, discard both that
    // pose and the old BEV rather than pairing data from different frames.
    InvalidateTemporalState();
    return false;
  }
  output->timing.preprocess_ms =
      std::chrono::duration<double, std::milli>(pack_end - pack_start).count();
  output->objects = std::move(decoded.detected_objects);
  // Preserve the deployed VAD-only straight-branch correction. It used to
  // live in common output config, incorrectly flattening FlowAD as well.
  if (output->command == TurnType::STRAIGHT) {
    for (auto& point : *decoded.trajectory.mutable_trajectory_point()) {
      point.mutable_path_point()->set_y(0.0);
    }
  }
  output->ego_plan.Swap(&decoded.trajectory);
  return true;
}

void E2EPlanner::InvalidateTemporalState() {
  first_frame_ = true;
  has_prev_canbus_pose_ = false;
#if USE_GPU == 1
  prev_bev_gpu_ready_ = false;
#else
  prev_bev_.clear();
#endif
}

bool E2EPlanner::Infer(const E2EObservation &observation,
                       E2EModelOutput *output) {
  if (output == nullptr) {
    return false;
  }
  turn_type_ = observation.command;
  if (observation.frame != nullptr) {
    observation.frame->ego_waypoints_are_absolute = false;
  }
  const bool ok = Plan(observation.frame, observation.routing,
                       observation.localization, observation.chassis,
                       observation.vis, &output->timing);
  if (ok) {
    output->timing.preprocess_ms = output->timing.image_pack_wall_ms +
                                   output->timing.metadata_pack_wall_ms;
  }
  output->command = turn_type_;
  output->agent_future_dt_s = 0.5;
  output->agent_future_points = 6;
  if (ok && observation.frame != nullptr) {
    observation.frame->ego_waypoints_are_absolute = true;
  }
  return ok;
}

E2EPlanner::~E2EPlanner() {
#if USE_GPU == 1
  if (inference_done_ != nullptr) {
    cudaEventDestroy(inference_done_);
  }
  if (image_preprocess_start_ != nullptr) {
    cudaEventDestroy(image_preprocess_start_);
  }
  if (image_preprocess_stop_ != nullptr) {
    cudaEventDestroy(image_preprocess_stop_);
  }
  if (inference_start_ != nullptr) {
    cudaEventDestroy(inference_start_);
  }
  if (inference_stop_ != nullptr) {
    cudaEventDestroy(inference_stop_);
  }
  if (prev_bev_gpu_ != nullptr) {
    cudaFree(prev_bev_gpu_);
    prev_bev_gpu_ = nullptr;
  }
#endif
}

namespace {

bool EnsureParentDirForFile(const std::string &file_path) {
  const size_t pos = file_path.find_last_of('/');
  if (pos == std::string::npos) {
    return true;
  }
  const std::string dir =
      (pos == 0) ? std::string("/") : file_path.substr(0, pos);
  return apollo::cyber::common::EnsureDirectory(dir);
}

void AppendDebugLine(const std::string &path, const std::string &line) {
  static std::mutex mu;
  std::lock_guard<std::mutex> lock(mu);
  if (!EnsureParentDirForFile(path)) {
    AERROR << "Failed to create parent directory for e2e debug file: " << path;
    return;
  }
  std::ofstream ofs(path, std::ios::out | std::ios::app);
  if (!ofs.is_open()) {
    AERROR << "Failed to open e2e debug file: " << path;
    return;
  }
  ofs << line << "\n";
}

void AppendRoutingDebugLine(const std::string &path, const std::string &line) {
  AppendDebugLine(path, line);
}

const char *TurnTypeLabel(TurnType t) {
  switch (t) {
    case TurnType::TURN_RIGHT:
      return "RIGHT";
    case TurnType::TURN_LEFT:
      return "LEFT";
    default:
      return "STRAIGHT";
  }
}

std::string FormatRoutingResponseSummary(
    const apollo::routing::RoutingResponse &r) {
  std::ostringstream o;
  o << "roads=" << r.road_size();
  for (int i = 0; i < r.road_size() && i < 8; ++i) {
    const auto &road = r.road(i);
    o << " |r" << i << ":pass=" << road.passage_size();
    if (road.passage_size() > 0 && road.passage(0).segment_size() > 0) {
      o << " first_lane=" << road.passage(0).segment(0).id();
    }
  }
  if (r.has_routing_request()) {
    const auto &rq = r.routing_request();
    o << " rq_wp=" << rq.waypoint_size();
    if (rq.waypoint_size() > 0) {
      const auto &w0 = rq.waypoint(0);
      o << " start_lane=" << w0.id() << " start_s=" << w0.s();
    }
    if (rq.waypoint_size() > 1) {
      const auto &we = rq.waypoint(rq.waypoint_size() - 1);
      o << " end_lane=" << we.id() << " end_s=" << we.s();
    }
  }
  if (r.has_measurement() && r.measurement().has_distance()) {
    o << " meas=" << r.measurement().distance() << "m";
  }
  return o.str();
}


// Apollo slots order: 0 front, 1 right_front, 2 left_front, 3 rear,
// 4 left_rear, 5 right_rear.
// 
// 训练侧在 {right_front, left_front, rear} 三路上的图像/标定存在一致性的
// 槽位错配，但在其环境中投影仍然自洽。部署侧图像严格按 Apollo 槽位
// (front, rf, lf, rear, lr, rr) 订阅，因此需要对从训练侧导出的 lidar2img
// 在 Apollo 槽位内做一次固定的 3 路循环纠正：
//   new[1]=old[2], new[2]=old[3], new[3]=old[1]  (RF<-LF<-REAR<-RF)，
// 保持 {0,4,5} 不变，这样 BEV 投影即可与真实相机语义对齐。
std::array<float, 96> ReorderLegacyProjection(
    const std::array<float, 96>& projection) {
  constexpr std::array<int, 6> kApolloSlots{0, 2, 3, 1, 4, 5};
  std::array<float, 96> ordered;
  for (size_t camera = 0; camera < kApolloSlots.size(); ++camera) {
    std::copy_n(projection.data() + 16 * kApolloSlots[camera], 16,
                ordered.data() + 16 * camera);
  }
  return ordered;
}

std::string JoinShape(const std::vector<int> &shape) {
  std::ostringstream os;
  os << "[";
  for (size_t i = 0; i < shape.size(); ++i) {
    if (i > 0) {
      os << ",";
    }
    os << shape[i];
  }
  os << "]";
  return os.str();
}

std::array<double, 3> TransformEgo2ToEgo1Vec(double x, double y, double z) {
  // get_data_vad_bd.py: ego2(y forward, x right) -> ego1(x forward, y left)
  // [x', y', z'] = [y, -x, z]
  return {y, -x, z};
}

void NormalizeQuaternion(float *qw, float *qx, float *qy, float *qz) {
  const float n = std::sqrt((*qw) * (*qw) + (*qx) * (*qx) + (*qy) * (*qy) +
                            (*qz) * (*qz));
  if (n > 1e-8f) {
    *qw /= n;
    *qx /= n;
    *qy /= n;
    *qz /= n;
  } else {
    *qw = 1.0f;
    *qx = 0.0f;
    *qy = 0.0f;
    *qz = 0.0f;
  }
}

void QuaternionToRotation(float qw, float qx, float qy, float qz, float R[3][3]) {
  const float xx = qx * qx;
  const float yy = qy * qy;
  const float zz = qz * qz;
  const float xy = qx * qy;
  const float xz = qx * qz;
  const float yz = qy * qz;
  const float wx = qw * qx;
  const float wy = qw * qy;
  const float wz = qw * qz;
  R[0][0] = 1.0f - 2.0f * (yy + zz);
  R[0][1] = 2.0f * (xy - wz);
  R[0][2] = 2.0f * (xz + wy);
  R[1][0] = 2.0f * (xy + wz);
  R[1][1] = 1.0f - 2.0f * (xx + zz);
  R[1][2] = 2.0f * (yz - wx);
  R[2][0] = 2.0f * (xz - wy);
  R[2][1] = 2.0f * (yz + wx);
  R[2][2] = 1.0f - 2.0f * (xx + yy);
}

void RotationToQuaternion(const float R[3][3], float *qw, float *qx, float *qy,
                          float *qz) {
  const float trace = R[0][0] + R[1][1] + R[2][2];
  if (trace > 0.0f) {
    const float s = std::sqrt(trace + 1.0f) * 2.0f;
    *qw = 0.25f * s;
    *qx = (R[2][1] - R[1][2]) / s;
    *qy = (R[0][2] - R[2][0]) / s;
    *qz = (R[1][0] - R[0][1]) / s;
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const float s = std::sqrt(1.0f + R[0][0] - R[1][1] - R[2][2]) * 2.0f;
    *qw = (R[2][1] - R[1][2]) / s;
    *qx = 0.25f * s;
    *qy = (R[0][1] + R[1][0]) / s;
    *qz = (R[0][2] + R[2][0]) / s;
  } else if (R[1][1] > R[2][2]) {
    const float s = std::sqrt(1.0f + R[1][1] - R[0][0] - R[2][2]) * 2.0f;
    *qw = (R[0][2] - R[2][0]) / s;
    *qx = (R[0][1] + R[1][0]) / s;
    *qy = 0.25f * s;
    *qz = (R[1][2] + R[2][1]) / s;
  } else {
    const float s = std::sqrt(1.0f + R[2][2] - R[0][0] - R[1][1]) * 2.0f;
    *qw = (R[1][0] - R[0][1]) / s;
    *qx = (R[0][2] + R[2][0]) / s;
    *qy = (R[1][2] + R[2][1]) / s;
    *qz = 0.25f * s;
  }
  NormalizeQuaternion(qw, qx, qy, qz);
}

void TransformEgo2ToEgo1Quat(float in_qw, float in_qx, float in_qy, float in_qz,
                             float *out_qw, float *out_qx, float *out_qy,
                             float *out_qz) {
  // R_ego1 = T * R_ego2 * T^T, T=[[0,1,0],[-1,0,0],[0,0,1]]
  float R[3][3];
  QuaternionToRotation(in_qw, in_qx, in_qy, in_qz, R);
  const float T[3][3] = {{0.0f, 1.0f, 0.0f}, {-1.0f, 0.0f, 0.0f},
                         {0.0f, 0.0f, 1.0f}};
  float TR[3][3] = {};
  float outR[3][3] = {};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) {
        TR[i][j] += T[i][k] * R[k][j];
      }
    }
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) {
        outR[i][j] += TR[i][k] * T[j][k];  // T^T
      }
    }
  }
  RotationToQuaternion(outR, out_qw, out_qx, out_qy, out_qz);
}

float YawFromQuaternionRad(float qw, float qx, float qy, float qz) {
  // Same convention as common quaternion_yaw in get_data_vad_bd pipeline.
  const float siny_cosp = 2.0f * (qw * qz + qx * qy);
  const float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
  return std::atan2(siny_cosp, cosy_cosp);
}

std::string TopObjectScores(const std::vector<base::ObjectPtr> &objs,
                            int max_count) {
  std::vector<float> s;
  s.reserve(objs.size());
  for (const auto &obj : objs) {
    if (obj != nullptr) {
      s.push_back(obj->confidence);
    }
  }
  std::sort(s.begin(), s.end(), std::greater<float>());
  std::ostringstream os;
  os << "[";
  const int n = std::min(static_cast<int>(s.size()), max_count);
  for (int i = 0; i < n; ++i) {
    if (i > 0) {
      os << ",";
    }
    os << std::fixed << std::setprecision(4) << s[i];
  }
  os << "]";
  return os.str();
}

std::string JsonFloatArrayCsv(const float *data, int count) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(8) << "[";
  if (data != nullptr && count > 0) {
    for (int i = 0; i < count; ++i) {
      if (i > 0) {
        os << ",";
      }
      os << data[i];
    }
  }
  os << "]";
  return os.str();
}

void AppendE2eIoDumpJsonl(
    std::uint64_t frame_id, double timestamp, const float *lidar2img,
    int lidar2img_count, const float *canbus, int canbus_count,
    const std::vector<base::ObjectPtr> &objs, int top_scores,
    const std::string &default_path) {
  const char *flag = std::getenv("APOLLO_E2E_IO_DUMP");
  if (flag == nullptr || flag[0] == '\0' || flag[0] == '0') {
    return;
  }
  const char *path_env = std::getenv("APOLLO_E2E_IO_DUMP_PATH");
  const char *path =
      (path_env != nullptr && path_env[0] != '\0') ? path_env : default_path.c_str();

  std::vector<float> scores;
  scores.reserve(objs.size());
  for (const auto &obj : objs) {
    if (obj != nullptr) {
      scores.push_back(obj->confidence);
    }
  }
  std::sort(scores.begin(), scores.end(), std::greater<float>());
  const int n_top = std::min(top_scores, static_cast<int>(scores.size()));

  std::ostringstream j;
  float cb_w = 0.0f;
  float cb_x = 0.0f;
  float cb_y = 0.0f;
  float cb_z = 0.0f;
  float cb_patch_rad = 0.0f;
  float cb_patch_deg = 0.0f;
  float cb_delta_deg = 0.0f;
  if (canbus != nullptr && canbus_count >= 18) {
    cb_w = canbus[3];
    cb_x = canbus[4];
    cb_y = canbus[5];
    cb_z = canbus[6];
    cb_patch_rad = canbus[16];
    cb_patch_deg = static_cast<float>(canbus[16] * 180.0 / M_PI);
    cb_delta_deg = canbus[17];
  }
  j << "{\"tag\":\"deploy\",\"frame_id\":" << frame_id << ",\"timestamp\":"
    << std::fixed << std::setprecision(6) << timestamp
    << ",\"lidar2img_apollo_flat\":" << JsonFloatArrayCsv(lidar2img, lidar2img_count)
    << ",\"can_bus\":" << JsonFloatArrayCsv(canbus, canbus_count)
    << ",\"can_bus_wxyz\":[" << std::fixed << std::setprecision(8) << cb_w
    << "," << cb_x << "," << cb_y << "," << cb_z << "]"
    << ",\"can_bus_patch_rad\":" << cb_patch_rad
    << ",\"can_bus_patch_deg\":" << cb_patch_deg
    << ",\"can_bus_delta_deg\":" << cb_delta_deg
    << ",\"pred_num_all\":" << objs.size() << ",\"pred_top_scores\":[";
  for (int i = 0; i < n_top; ++i) {
    if (i > 0) {
      j << ",";
    }
    j << std::fixed << std::setprecision(6) << scores[i];
  }
  j << "]}";

  static std::mutex io_mu;
  std::lock_guard<std::mutex> lock(io_mu);
  const std::string path_str(path);
  if (!EnsureParentDirForFile(path_str)) {
    AERROR << "Failed to create parent directory for E2E IO dump: " << path_str;
    return;
  }
  std::ofstream ofs(path_str, std::ios::out | std::ios::app);
  if (!ofs.is_open()) {
    AERROR << "APOLLO_E2E_IO_DUMP: failed to open " << path_str;
    return;
  }
  ofs << j.str() << "\n";
}

std::string FirstValues(const float *data, int count, int max_count) {
  std::ostringstream os;
  os << "[";
  if (data != nullptr && count > 0) {
    const int n = std::min(count, max_count);
    for (int i = 0; i < n; ++i) {
      if (i > 0) {
        os << ",";
      }
      if (std::isnan(data[i])) {
        os << "nan";
      } else if (!std::isfinite(data[i])) {
        os << (data[i] > 0 ? "inf" : "-inf");
      } else {
        os << std::fixed << std::setprecision(6) << data[i];
      }
    }
  }
  os << "]";
  return os.str();
}

struct FloatStats {
  float min = std::numeric_limits<float>::infinity();
  float max = -std::numeric_limits<float>::infinity();
  int nan_count = 0;
  int inf_count = 0;
  int finite_count = 0;
};

// Postprocess sometimes needs only the first element of a tensor (finite guard,
// debug scalar). Going through Blob::cpu_data() there forces the whole tensor
// D2H (10.24 MB for bev_embed at 10000x256) via SyncedMemory::to_cpu(), which
// is pure waste on every production frame. Read one element straight off the
// device instead; fall back to the host tensor when the blob is not GPU-owned.
float ReadBlobFirstElement(const base::BlobPtr<float> &blob) {
#if USE_GPU == 1
  if (blob->head() == base::SyncedMemory::HEAD_AT_GPU) {
    float value = 0.0f;
    // Blocking copy, same stream semantics as the cudaMemcpy inside
    // SyncedMemory::to_cpu(), so ordering against inference is unchanged.
    BASE_GPU_CHECK(cudaMemcpy(&value, blob->gpu_data(), sizeof(float),
                              cudaMemcpyDeviceToHost));
    return value;
  }
#endif
  return blob->cpu_data()[0];
}

FloatStats ComputeStats(const float *data, int count) {
  FloatStats st;
  if (data == nullptr || count <= 0) {
    return st;
  }
  for (int i = 0; i < count; ++i) {
    const float v = data[i];
    if (std::isnan(v)) {
      ++st.nan_count;
      continue;
    }
    if (!std::isfinite(v)) {
      ++st.inf_count;
      continue;
    }
    ++st.finite_count;
    st.min = std::min(st.min, v);
    st.max = std::max(st.max, v);
  }
  if (st.finite_count == 0) {
    st.min = 0.0f;
    st.max = 0.0f;
  }
  return st;
}

bool DebugLocalCanbus() {
  const char *v = std::getenv("APOLLO_E2E_DEBUG_LOCAL_CANBUS");
  return v != nullptr && std::string(v) == "1";
}

float AgentScoreThreshold(const e2e::ModelParam &mp) {
  // Diagnostic A/B override, off unless the env var is set. It only changes
  // which queries are published; it cannot create detections the model did
  // not propose.
  if (const char *env = std::getenv("APOLLO_E2E_SCORE_THR");
      env != nullptr && env[0] != '\0') {
    char *end = nullptr;
    const float parsed = std::strtof(env, &end);
    if (end != env && std::isfinite(parsed) && parsed > 0.0f && parsed < 1.0f) {
      return parsed;
    }
    AWARN << "Ignoring invalid APOLLO_E2E_SCORE_THR=" << env;
  }
  if (mp.has_score_threshold() && mp.score_threshold() > 0.0f) {
    return mp.score_threshold();
  }
  return 0.3f;
}

float MapScoreThreshold(const e2e::ModelParam &mp) {
  if (mp.has_map_score_threshold() && mp.map_score_threshold() > 0.0f) {
    return mp.map_score_threshold();
  }
  return 0.5f;
}

inline float SafeSigmoid(float x) {
  if (!std::isfinite(x)) {
    return 0.0f;
  }
  if (x >= 0.0f) {
    const float z = std::exp(-x);
    return 1.0f / (1.0f + z);
  }
  const float z = std::exp(x);
  return z / (1.0f + z);
}

int CountMapPass(const base::BlobPtr<float> &map_class_blob, int num_map_query,
                 int num_map_classes, float score_thr) {
  if (map_class_blob == nullptr || num_map_query <= 0 || num_map_classes <= 0) {
    return 0;
  }
  const float *mc = map_class_blob->cpu_data();
  int passed = 0;
  for (int i = 0; i < num_map_query; ++i) {
    float max_prob = 0.0f;
    for (int c = 0; c < num_map_classes; ++c) {
      const float p = SafeSigmoid(mc[i * num_map_classes + c]);
      max_prob = std::max(max_prob, p);
    }
    if (max_prob >= score_thr) {
      ++passed;
    }
  }
  return passed;
}

std::string SigmoidTopK(const float *data, int count, int max_count) {
  if (data == nullptr || count <= 0 || max_count <= 0) {
    return "[]";
  }
  std::vector<float> vals;
  vals.reserve(count);
  for (int i = 0; i < count; ++i) {
    vals.push_back(SafeSigmoid(data[i]));
  }
  std::sort(vals.begin(), vals.end(), std::greater<float>());
  std::ostringstream os;
  os << "[";
  const int n = std::min(static_cast<int>(vals.size()), max_count);
  for (int i = 0; i < n; ++i) {
    if (i > 0) {
      os << ",";
    }
    os << std::fixed << std::setprecision(4) << vals[i];
  }
  os << "]";
  return os.str();
}

// Where the per-query candidates go in the decoder. A missed object can be a
// detector miss (no query reaches the threshold) or a policy rejection
// (confidence passes but the nuScenes x/y/z decode gate drops it). Without
// this split, lowering the threshold is guesswork.
struct DecodeStats {
  int num_query = 0;
  int num_classes = 0;
  float threshold = 0.0f;
  int pass_threshold = 0;   // best-class confidence >= threshold
  int range_rejected = 0;   // passed threshold, outside the decode box
  int kept = 0;             // actually published (after top-k)
  int truncated = 0;        // dropped only by the top-k cut
  float best_conf = 0.0f;
  std::array<int, 5> conf_hist{{0, 0, 0, 0, 0}};  // <0.1,<0.3,<0.5,<0.7,>=0.7
  std::vector<int> class_pass;   // per class, after threshold only
  std::vector<int> class_kept;   // per class, published
  // Up to a handful of range-rejected candidates: cx, cy, cz, conf, class.
  std::vector<std::array<float, 5>> rejected;
  // Published objects in the model frame: class, cx, cy, conf (max 30).
  std::vector<std::array<float, 4>> objects;
};

void AppendDecodeDumpLine(const std::string &path, std::uint64_t frame_id,
                          double ts, const DecodeStats &st) {
  std::ostringstream j;
  j << "{\"tag\":\"decode\",\"frame_id\":" << frame_id << ",\"ts\":" << std::fixed
    << std::setprecision(6) << ts << ",\"nq\":" << st.num_query
    << ",\"nc\":" << st.num_classes << ",\"thr\":" << st.threshold
    << ",\"best_conf\":" << st.best_conf << ",\"conf_hist\":[";
  for (size_t i = 0; i < st.conf_hist.size(); ++i) {
    if (i > 0) {
      j << ",";
    }
    j << st.conf_hist[i];
  }
  j << "],\"pass_thr\":" << st.pass_threshold
    << ",\"range_rejected\":" << st.range_rejected << ",\"kept\":" << st.kept
    << ",\"truncated\":" << st.truncated << ",\"class_pass\":[";
  for (size_t i = 0; i < st.class_pass.size(); ++i) {
    if (i > 0) {
      j << ",";
    }
    j << st.class_pass[i];
  }
  j << "],\"class_kept\":[";
  for (size_t i = 0; i < st.class_kept.size(); ++i) {
    if (i > 0) {
      j << ",";
    }
    j << st.class_kept[i];
  }
  j << "],\"rejected\":[";
  for (size_t i = 0; i < st.rejected.size(); ++i) {
    if (i > 0) {
      j << ",";
    }
    const auto &r = st.rejected[i];
    j << "[" << r[0] << "," << r[1] << "," << r[2] << "," << r[3] << ","
      << static_cast<int>(r[4]) << "]";
  }
  j << "],\"objs\":[";
  for (size_t i = 0; i < st.objects.size(); ++i) {
    if (i > 0) {
      j << ",";
    }
    const auto &o = st.objects[i];
    j << "[" << static_cast<int>(o[0]) << "," << o[1] << "," << o[2] << ","
      << o[3] << "]";
  }
  j << "]}";
  AppendDebugLine(path, j.str());
}

// Env-gated; never enabled in a normal run. Value is a path, or "1" for the
// default location under the existing debug-log directory.
const char *DecodeDumpPath() {
  const char *v = std::getenv("APOLLO_E2E_DECODE_DUMP");
  if (v == nullptr || v[0] == '\0' || v[0] == '0') {
    return nullptr;
  }
  if (std::string(v) == "1") {
    return "e2e_log/e2e_decode_dump.jsonl";
  }
  return v;
}

void DecodeObjectsSigmoidTopK(
    const base::BlobPtr<float> &box3ds, const base::BlobPtr<float> &labels,
    const base::BlobPtr<float> &traj_class, const base::BlobPtr<float> &traj,
    const base::BlobPtr<float> &ego_trajectory,
    const std::vector<base::ObjectSubType> &types, TurnType turn_type,
    int topk, float score_threshold, std::vector<base::ObjectPtr> *objects,
    apollo::common::Trajectory *planning_msg, DecodeStats *stats) {
  ACHECK(objects != nullptr);
  ACHECK(planning_msg != nullptr);
  objects->clear();
  planning_msg->clear_trajectory_point();
  if (box3ds == nullptr || labels == nullptr || traj_class == nullptr ||
      traj == nullptr || ego_trajectory == nullptr) {
    return;
  }
  const std::vector<int> cls_shape = labels->shape();
  if (cls_shape.size() != 3) {
    return;
  }
  const int num_query = cls_shape[1];
  const int num_classes = cls_shape[2];
  if (num_query <= 0 || num_classes <= 0) {
    return;
  }
  const float *bbox_ptr = box3ds->cpu_data();
  const float *label_ptr = labels->cpu_data();
  const float *traj_ptr = traj->cpu_data();
  const float *traj_cls_ptr = traj_class->cpu_data();
  const float *ego_traj_ptr = ego_trajectory->cpu_data();

  constexpr float kXMin = -20.0f;
  constexpr float kXMax = 20.0f;
  constexpr float kYMin = -35.0f;
  constexpr float kYMax = 35.0f;
  constexpr float kZMin = -10.0f;
  constexpr float kZMax = 10.0f;
  constexpr int kObjFeat = 10;
  constexpr int kPredFeat = 6;
  constexpr int kPredTs = 6;

  if (stats != nullptr) {
    stats->num_query = num_query;
    stats->num_classes = num_classes;
    stats->threshold = score_threshold;
    stats->class_pass.assign(num_classes, 0);
    stats->class_kept.assign(num_classes, 0);
    stats->best_conf = 0.0f;
  }

  auto push_object = [&](int q, int label, float conf) -> bool {
    if (q < 0 || q >= num_query || label < 0 ||
        label >= static_cast<int>(types.size())) {
      return false;
    }
    base::ObjectPtr obj(new base::Object());
    E2EUtil::FillBBox3d(bbox_ptr + q * kObjFeat, obj);
    if (obj->center(0) < kXMin || obj->center(0) > kXMax ||
        obj->center(1) < kYMin || obj->center(1) > kYMax ||
        obj->center(2) < kZMin || obj->center(2) > kZMax) {
      return false;
    }
    obj->sub_type = types[label];
    obj->type = base::kSubType2TypeMap.at(obj->sub_type);
    obj->type_probs.assign(static_cast<int>(base::ObjectType::MAX_OBJECT_TYPE),
                           0.0f);
    obj->sub_type_probs.assign(
        static_cast<int>(base::ObjectSubType::MAX_OBJECT_TYPE), 0.0f);
    obj->type_probs[static_cast<int>(obj->type)] = conf;
    obj->sub_type_probs[static_cast<int>(obj->sub_type)] = conf;
    obj->confidence = conf;
    int best_traj = 0;
    float best_traj_score = -std::numeric_limits<float>::infinity();
    for (int t = 0; t < kPredFeat; ++t) {
      const float s = traj_cls_ptr[q * kPredFeat + t];
      if (s > best_traj_score) {
        best_traj_score = s;
        best_traj = t;
      }
    }
    E2EUtil::GetTrajectory(
        traj_ptr + q * kPredFeat * kPredTs * 2 + best_traj * kPredTs * 2,
        obj->drops);
    objects->push_back(obj);
    return true;
  };

  {
    struct QueryCand {
      int q = 0;
      int label = 0;
      float score = 0.0f;
    };
    std::vector<QueryCand> cands;
    cands.reserve(num_query);
    for (int q = 0; q < num_query; ++q) {
      int best_c = 0;
      float best_logit = label_ptr[q * num_classes];
      for (int c = 1; c < num_classes; ++c) {
        const float lg = label_ptr[q * num_classes + c];
        if (lg > best_logit) {
          best_logit = lg;
          best_c = c;
        }
      }
      const float conf = SafeSigmoid(best_logit);
      if (stats != nullptr) {
        stats->best_conf = std::max(stats->best_conf, conf);
        int bucket = conf < 0.1f ? 0 : (conf < 0.3f ? 1 : (conf < 0.5f ? 2
                                                        : (conf < 0.7f ? 3 : 4)));
        ++stats->conf_hist[bucket];
      }
      if (conf < score_threshold) {
        continue;
      }
      const float *row = bbox_ptr + q * kObjFeat;
      const float cx = row[0];
      const float cy = row[1];
      const float cz = row[4];
      if (stats != nullptr) {
        ++stats->pass_threshold;
        if (best_c >= 0 && best_c < num_classes) {
          ++stats->class_pass[best_c];
        }
      }
      if (cx < kXMin || cx > kXMax || cy < kYMin || cy > kYMax || cz < kZMin ||
          cz > kZMax) {
        if (stats != nullptr) {
          ++stats->range_rejected;
          if (stats->rejected.size() < 8) {
            stats->rejected.push_back(
                {cx, cy, cz, conf, static_cast<float>(best_c)});
          }
        }
        continue;
      }
      cands.push_back({q, best_c, conf});
    }
    std::sort(cands.begin(), cands.end(),
              [](const QueryCand &a, const QueryCand &b) {
                return a.score > b.score;
              });
    const int take = std::min(topk, static_cast<int>(cands.size()));
    if (stats != nullptr) {
      stats->truncated = static_cast<int>(cands.size()) - take;
    }
    for (int i = 0; i < take; ++i) {
      if (push_object(cands[i].q, cands[i].label, cands[i].score)) {
        if (stats != nullptr) {
          ++stats->kept;
          if (cands[i].label >= 0 && cands[i].label < num_classes) {
            ++stats->class_kept[cands[i].label];
          }
          if (stats->objects.size() < 30) {
            const float *row = bbox_ptr + cands[i].q * kObjFeat;
            stats->objects.push_back({static_cast<float>(cands[i].label), row[0],
                                      row[1], cands[i].score});
          }
        }
      }
    }
  }

  // Network ego branch is nuScenes (y forward, x right) deltas, 0.5 s apart.
  // Publish Apollo lidar points: x forward, y left, cumulative meters.
  const int start_index = static_cast<int>(turn_type) * 6 * 2;
  double abs_x = 0.0;
  double abs_y = 0.0;
  for (int i = 0; i < 6; ++i) {
    const double nus_x = ego_traj_ptr[start_index + i * 2];
    const double nus_y = ego_traj_ptr[start_index + i * 2 + 1];
    abs_x += nus_y;
    abs_y += -nus_x;
    auto *temp_point = planning_msg->add_trajectory_point();
    temp_point->mutable_path_point()->set_x(abs_x);
    temp_point->mutable_path_point()->set_y(abs_y);
    temp_point->set_relative_time(0.5 * (i + 1));
  }
}

void FillSyntheticChassisFromLocalization(
    const localization::LocalizationEstimate &loc, canbus::Chassis *chassis) {
  if (chassis == nullptr) {
    return;
  }
  chassis->Clear();
  double speed = 0.0;
  if (loc.pose().has_linear_velocity()) {
    const double vx = loc.pose().linear_velocity().x();
    const double vy = loc.pose().linear_velocity().y();
    speed = std::hypot(vx, vy);
  }
  chassis->set_speed_mps(static_cast<float>(speed));
}

}  // namespace

void E2EPlanner::Mat2Vec(const cv::Mat &im, float *data) {
  ACHECK(nullptr != data);
  int rh = im.rows;
  int rw = im.cols;
  int rc = im.channels();

  for (int i = 0; i < rc; ++i) {
    cv::extractChannel(im, cv::Mat(rh, rw, CV_32FC1, data + i * rh * rw), i);
  }
}

bool E2EPlanner::ImagePreprocess(const CameraFrame *frame,
                                 base::BlobPtr<float> input_img_blob) {
#if USE_GPU == 1
  image_timing_recorded_ = false;
#endif
  DataProvider::ImageOptions image_options;
  // FillDataProviderFromDriversImage stores BGR. Keep that representation and
  // reorder channels in the normalization pass instead of allocating the
  // DataProvider's full-frame RGB scratch image on every camera.
  image_options.target_color = base::Color::BGR;

  constexpr int kPadDivisor = 32;
  constexpr int camera_num = 6;

  // DataProvider is already resized to the model content dimensions. Reading
  // its metadata avoids a redundant GetImage() for camera 0 just to discover
  // the same geometry before the real six-camera packing loop.
  if (frame == nullptr || frame->data_provider.size() != camera_num ||
      input_img_blob == nullptr || frame->data_provider[0] == nullptr) {
    return false;
  }
  const int src_h = frame->data_provider[0]->src_height();
  const int src_w = frame->data_provider[0]->src_width();
  if (src_h <= 0 || src_w <= 0) {
    return false;
  }
  int pad_h = src_h;
  int pad_w = src_w;
  if (pad_h % kPadDivisor != 0) {
    pad_h = ((pad_h / kPadDivisor) + 1) * kPadDivisor;
  }
  if (pad_w % kPadDivisor != 0) {
    pad_w = ((pad_w / kPadDivisor) + 1) * kPadDivisor;
  }
  img_height_crop_ = pad_h;
  img_width_crop_ = pad_w;

  // 预取 normalize 参数，避免循环内重复构造 vector
  common::Normalize normalize_cfg = model_param_.normalize();
  const float mean0 = normalize_cfg.mean(0);
  const float mean1 = normalize_cfg.mean(1);
  const float mean2 = normalize_cfg.mean(2);
  const float istd0 = 1.0f / normalize_cfg.std(0);
  const float istd1 = 1.0f / normalize_cfg.std(1);
  const float istd2 = 1.0f / normalize_cfg.std(2);

  const int single_cam_floats = 3 * pad_h * pad_w;
  if (input_img_blob->count() != camera_num * single_cam_floats) {
    AERROR << "VAD image geometry does not match the model input blob";
    return false;
  }
#if USE_GPU == 1
  // Diagnostic reference path, not a silent fallback on CUDA errors.
  static const bool cpu_preprocess = [] {
    const char *env = std::getenv("APOLLO_E2E_CPU_PREPROCESS");
    return env != nullptr && env[0] != '\0' && env[0] != '0';
  }();
  if (!cpu_preprocess) {
    if (gpu_timing_enabled_) {
      BASE_GPU_CHECK(cudaEventRecord(image_preprocess_start_, 0));
    }
    float *dst = input_img_blob->mutable_gpu_data();
    const float means[3] = {mean0, mean1, mean2};
    const float inv_std[3] = {istd0, istd1, istd2};
    for (int i = 0; i < camera_num; ++i) {
      base::Image8U bgr;
      if (!frame->data_provider[i]->GetImage(image_options, &bgr) ||
          bgr.rows() != src_h || bgr.cols() != src_w || bgr.channels() != 3) {
        AERROR << "Invalid VAD image for camera " << i;
        return false;
      }
      const auto status = NormalizeImageGpu(
          bgr.gpu_data(), src_h, src_w, bgr.width_step(), pad_h, pad_w,
          means, inv_std, dst + i * single_cam_floats, true);
      if (status != cudaSuccess) {
        AERROR << "VAD GPU image packing failed: " << cudaGetErrorString(status);
        return false;
      }
    }
    if (gpu_timing_enabled_) {
      // Read elapsed time after the existing inference completion wait. Do not
      // introduce a new stream synchronization into image packing.
      BASE_GPU_CHECK(cudaEventRecord(image_preprocess_stop_, 0));
      image_timing_recorded_ = true;
    }
    return true;
  }
#endif
  float *img_data_ptr = input_img_blob->mutable_cpu_data();

  // 并行处理 6 路（每路 DataProvider 独立，写入不同 blob 区域，无竞争）
  auto process_cam = [&](int i) -> bool {
    base::Image8U cam_image;
    if (!frame->data_provider[i]->GetImage(image_options, &cam_image) ||
        cam_image.rows() != src_h || cam_image.cols() != src_w ||
        cam_image.channels() != 3) {
      AERROR << "Invalid VAD image for camera " << i;
      return false;
    }

    float *dst_ch0 = img_data_ptr + i * single_cam_floats;
    float *dst_ch1 = dst_ch0 + pad_h * pad_w;
    float *dst_ch2 = dst_ch1 + pad_h * pad_w;
    if (pad_h != src_h || pad_w != src_w) {
      std::memset(dst_ch0, 0, single_cam_floats * sizeof(float));
    }

    // 一次遍历完成: uint8->float + normalize + HWC->CHW
    const uint8_t *src_ptr = cam_image.cpu_data();
    for (int h = 0; h < src_h; ++h) {
      const uint8_t *row = src_ptr + h * src_w * 3;
      float *out0 = dst_ch0 + h * pad_w;
      float *out1 = dst_ch1 + h * pad_w;
      float *out2 = dst_ch2 + h * pad_w;
      for (int w = 0; w < src_w; ++w) {
        // DataProvider stores BGR; write the model's RGB planes without an
        // intermediate full-frame channel-swap buffer.
        out0[w] = (static_cast<float>(row[w * 3 + 2]) - mean0) * istd0;
        out1[w] = (static_cast<float>(row[w * 3 + 1]) - mean1) * istd1;
        out2[w] = (static_cast<float>(row[w * 3 + 0]) - mean2) * istd2;
      }
    }
    return true;
  };

  std::vector<std::future<bool>> preprocess_futures;
  preprocess_futures.reserve(camera_num);
  for (int i = 0; i < camera_num; ++i) {
    preprocess_futures.push_back(std::async(std::launch::async, process_cam, i));
  }
  for (auto &f : preprocess_futures) {
    if (!f.get()) {
      return false;
    }
  }

  return true;
}

bool E2EPlanner::InitProjection() {
  constexpr float kLegacyImageWidth = 768.0f;
  float sx = static_cast<float>(width_) / kLegacyImageWidth;
  float sy = sx;
  if (model_param_.has_camera_projection()) {
    const auto& calibration = model_param_.camera_projection();
    const auto& values = calibration.lidar_to_image();
    if (calibration.image_width() == 0 || calibration.image_height() == 0 ||
        values.size() != static_cast<int>(lidar2img_.size()) ||
        !std::all_of(values.begin(), values.end(),
                     [](float value) { return std::isfinite(value); })) {
      AERROR << "VAD camera_projection requires positive image dimensions "
                "and six finite 4x4 matrices";
      return false;
    }
    for (size_t camera = 0; camera < lidar2img_.size() / 16; ++camera) {
      const auto* matrix = values.data() + 16 * camera;
      if (matrix[12] != 0.0f || matrix[13] != 0.0f || matrix[14] != 0.0f ||
          matrix[15] != 1.0f ||
          Eigen::Map<const Eigen::Vector3f>(matrix + 8).squaredNorm() < 1e-8f) {
        AERROR << "Invalid VAD projection for camera slot " << camera;
        return false;
      }
    }
    std::copy(values.begin(), values.end(), lidar2img_.begin());
    sx = static_cast<float>(width_) / calibration.image_width();
    sy = static_cast<float>(height_) / calibration.image_height();
    AINFO << "VAD: loaded camera_projection in channel order ("
          << calibration.image_width() << "x" << calibration.image_height()
          << ")";
  } else {
    lidar2img_ = ReorderLegacyProjection(kLegacyLidar2Img);
    if (const char *env = std::getenv("APOLLO_E2E_LIDAR2IMG_SCALE");
        env != nullptr && env[0] != '\0') {
      char *end = nullptr;
      const float parsed = std::strtof(env, &end);
      if (end == env || !std::isfinite(parsed) || parsed <= 0.1f ||
          parsed >= 3.0f) {
        AWARN << "E2E: ignoring invalid APOLLO_E2E_LIDAR2IMG_SCALE=" << env;
      } else {
        AWARN << "E2E: overriding lidar2img pixel-row scale " << parsed
              << " (default " << sx << " for a " << width_
              << "px-wide input)";
        sx = sy = parsed;
      }
    }
  }
  // VAD pads the resized image at the bottom/right. Pixel coordinates need
  // only the resize because the content origin is unchanged.
  for (size_t camera = 0; camera < lidar2img_.size() / 16; ++camera) {
    float* matrix = lidar2img_.data() + 16 * camera;
    for (int col = 0; col < 4; ++col) {
      matrix[col] *= sx;
      matrix[4 + col] *= sy;
    }
  }
  AINFO << "VAD: lidar2img pixel-row scales " << sx << ", " << sy;
  return true;
}

bool E2EPlanner::ImageExtrinsicPreprocess(
    base::BlobPtr<float> input_lidar2img_blob) {
  if (input_lidar2img_blob == nullptr ||
      input_lidar2img_blob->count() != static_cast<int>(lidar2img_.size())) {
    AERROR << "VAD lidar2img blob does not match the six-camera projection";
    return false;
  }
  std::copy(lidar2img_.begin(), lidar2img_.end(),
            input_lidar2img_blob->mutable_cpu_data());
  return true;
}

bool E2EPlanner::CanbusPreprocess(
    base::BlobPtr<float> canbus_blob,
    std::shared_ptr<canbus::Chassis> chassis,
    std::shared_ptr<localization::LocalizationEstimate> localization) {
  float *canbus_data_ptr = canbus_blob->mutable_cpu_data();
  const auto &pose = localization->pose();
  const double pos_x = pose.position().x();
  const double pos_y = pose.position().y();
  const double pos_z = pose.position().z();

  if (DebugLocalCanbus()) {
    const float px = static_cast<float>(pos_x);
    const float py = static_cast<float>(pos_y);
    float canbus_x = px;
    float canbus_y = py;
    if (!has_canbus_origin_) {
      canbus_origin_x_ = px;
      canbus_origin_y_ = py;
      has_canbus_origin_ = true;
    }
    const float dx = px - canbus_origin_x_;
    const float dy = py - canbus_origin_y_;
    // Legacy experiment: x<-y, y<--x vs first pose (not VAD training layout).
    canbus_x = dy;
    canbus_y = -dx;
    std::vector<float> canbus_data;
    canbus_data.push_back(canbus_x);
    canbus_data.push_back(canbus_y);
    canbus_data.push_back(static_cast<float>(pos_z));
    canbus_data.push_back(static_cast<float>(pose.orientation().qx()));
    canbus_data.push_back(static_cast<float>(pose.orientation().qy()));
    canbus_data.push_back(static_cast<float>(pose.orientation().qz()));
    canbus_data.push_back(static_cast<float>(pose.orientation().qw()));
    std::fill_n(std::back_inserter(canbus_data), 9, 0.0f);
    canbus_data.push_back(static_cast<float>(pose.heading()));
    canbus_data.push_back(
        static_cast<float>(pose.heading() / M_PI * 180.0));
    memcpy(canbus_data_ptr, canbus_data.data(),
           canbus_data.size() * sizeof(float));
    return true;
  }

  // Default: match get_data_vad_bd + VAD NuScenes pipeline.
  // 1) Apollo ego2 frame -> nuscenes ego1 frame for translation / rotation /
  //    velocity / acceleration / angular velocity.
  // 2) Build can_bus like nuscenes_vad_dataset.get_data_info + union2one.
  float qw = 1.0f;
  float qx = 0.0f;
  float qy = 0.0f;
  float qz = 0.0f;
  if (pose.has_orientation()) {
    qw = static_cast<float>(pose.orientation().qw());
    qx = static_cast<float>(pose.orientation().qx());
    qy = static_cast<float>(pose.orientation().qy());
    qz = static_cast<float>(pose.orientation().qz());
  }

  float ax = 0.0f;
  float ay = 0.0f;
  float az = 0.0f;
  if (pose.has_linear_acceleration()) {
    ax = static_cast<float>(pose.linear_acceleration().x());
    ay = static_cast<float>(pose.linear_acceleration().y());
    az = static_cast<float>(pose.linear_acceleration().z());
  }
  float avx = 0.0f;
  float avy = 0.0f;
  float avz = 0.0f;
  if (pose.has_angular_velocity()) {
    avx = static_cast<float>(pose.angular_velocity().x());
    avy = static_cast<float>(pose.angular_velocity().y());
    avz = static_cast<float>(pose.angular_velocity().z());
  }
  float vx = 0.0f;
  float vy = 0.0f;
  float vz = 0.0f;
  if (pose.has_linear_velocity()) {
    vx = static_cast<float>(pose.linear_velocity().x());
    vy = static_cast<float>(pose.linear_velocity().y());
    vz = static_cast<float>(pose.linear_velocity().z());
  }
  // ego2 -> ego1 transform (same as get_data_vad_bd.py). Keep the large
  // localization translation in double until the frame-to-frame difference;
  // converting UTM-scale coordinates to float first quantizes motion to about
  // half a metre.
  const auto pos_t = TransformEgo2ToEgo1Vec(pos_x, pos_y, pos_z);
  const auto acc_t = TransformEgo2ToEgo1Vec(
      static_cast<double>(ax), static_cast<double>(ay), static_cast<double>(az));
  const auto av_t = TransformEgo2ToEgo1Vec(
      static_cast<double>(avx), static_cast<double>(avy), static_cast<double>(avz));
  const auto vel_t = TransformEgo2ToEgo1Vec(
      static_cast<double>(vx), static_cast<double>(vy), static_cast<double>(vz));
  float qw_t = 1.0f;
  float qx_t = 0.0f;
  float qy_t = 0.0f;
  float qz_t = 0.0f;
  TransformEgo2ToEgo1Quat(qw, qx, qy, qz, &qw_t, &qx_t, &qy_t, &qz_t);

  // Follow training-side can_bus[-2/-1]: yaw from transformed quaternion.
  const double heading_rad =
      static_cast<double>(YawFromQuaternionRad(qw_t, qx_t, qy_t, qz_t));
  double patch_deg = heading_rad * 180.0 / M_PI;
  while (patch_deg < 0.0) {
    patch_deg += 360.0;
  }
  while (patch_deg >= 360.0) {
    patch_deg -= 360.0;
  }

  const bool pos_has_nan =
      std::isnan(pos_t[0]) || std::isnan(pos_t[1]) || std::isnan(pos_t[2]);
  const bool stream_start = first_frame_;
  float d0 = 0.0f;
  float d1 = 0.0f;
  float d2 = 0.0f;
  float delta_patch_deg = 0.0f;
  if (!stream_start && has_prev_canbus_pose_ && !pos_has_nan) {
    d0 = pos_t[0] - static_cast<float>(prev_canbus_pos_x_);
    d1 = pos_t[1] - static_cast<float>(prev_canbus_pos_y_);
    d2 = pos_t[2] - static_cast<float>(prev_canbus_pos_z_);
    delta_patch_deg =
        static_cast<float>(patch_deg - prev_canbus_patch_deg_);
  }

  const float patch_rad =
      static_cast<float>(patch_deg * static_cast<double>(M_PI) / 180.0);

  // The training-side can_bus layout is not documented in the deployed model.
  // The BEVFormer detector in this repo, deployed on the same vehicle and
  // trained on the same nuScenes-style data, builds it as: current world pose
  // in [0:3], the same quaternion component in [3:7], zeros in [7:16], the
  // absolute yaw in [16], and then subtracts the previous frame from [0:3] and
  // [17] when prev_bev is used. Diagnostics compare that layout against the
  // frame-to-frame form this file has been using:
  //   delta_rot   (default) frame-to-frame delta after the ego2->ego1 axes
  //               change, plus the yaw delta in can_bus[17];
  //   delta_world frame-to-frame delta in the localization axes, same yaw
  //               delta;
  //   abs         absolute ego pose in the ego1 axes, absolute yaw in [17];
  //   ref         the BEVFormer detector layout above.
  // Only the temporal state depends on this; current-frame detections do not.
  static const std::string canbus_mode = [] {
    const char *env = std::getenv("APOLLO_E2E_CANBUS_MODE");
    return std::string(env != nullptr ? env : "");
  }();
  double raw_yaw_rad = pose.heading();
  while (raw_yaw_rad < 0.0) raw_yaw_rad += 2.0 * M_PI;
  while (raw_yaw_rad >= 2.0 * M_PI) raw_yaw_rad -= 2.0 * M_PI;
  float delta_raw_yaw_deg = 0.0f;
  if (!stream_start && has_prev_canbus_pose_) {
    double dyaw = raw_yaw_rad - prev_canbus_raw_yaw_rad_;
    while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
    while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
    delta_raw_yaw_deg = static_cast<float>(dyaw * 180.0 / M_PI);
  }

  std::array<float, 18> cb{};
  cb[3] = qw_t;
  cb[4] = qx_t;
  cb[5] = qy_t;
  cb[6] = qz_t;
  cb[7] = acc_t[0];
  cb[8] = acc_t[1];
  cb[9] = acc_t[2] + 9.8f;
  cb[10] = av_t[0];
  cb[11] = av_t[1];
  cb[12] = av_t[2];
  cb[13] = vel_t[0];
  cb[14] = 0.0f;
  cb[15] = 0.0f;
  cb[16] = patch_rad;
  if (canbus_mode == "abs") {
    cb[0] = pos_t[0];
    cb[1] = pos_t[1];
    cb[2] = pos_t[2];
    cb[17] = stream_start ? 0.0f : static_cast<float>(patch_deg);
  } else if (canbus_mode == "ref") {
    cb[0] = stream_start ? 0.0f : static_cast<float>(pos_x - prev_canbus_world_x_);
    cb[1] = stream_start ? 0.0f : static_cast<float>(pos_y - prev_canbus_world_y_);
    cb[2] = stream_start ? 0.0f : static_cast<float>(pos_z - prev_canbus_world_z_);
    cb[3] = qw;
    cb[4] = qw;
    cb[5] = qw;
    cb[6] = qw;
    cb[16] = static_cast<float>(raw_yaw_rad);
    cb[17] = stream_start ? 0.0f : delta_raw_yaw_deg;
  } else if (canbus_mode == "delta_world") {
    cb[0] = stream_start ? 0.0f : static_cast<float>(pos_x - prev_canbus_world_x_);
    cb[1] = stream_start ? 0.0f : static_cast<float>(pos_y - prev_canbus_world_y_);
    cb[2] = stream_start ? 0.0f : static_cast<float>(pos_z - prev_canbus_world_z_);
    cb[17] = stream_start ? 0.0f : delta_patch_deg;
  } else {
    cb[0] = d0;
    cb[1] = d1;
    cb[2] = d2;
    cb[17] = stream_start ? 0.0f : delta_patch_deg;
  }

  for (auto &v : cb) {
    if (std::isnan(v) || std::isinf(v)) v = 0.0f;
  }
  memcpy(canbus_data_ptr, cb.data(), cb.size() * sizeof(float));

  if (!pos_has_nan) {
    prev_canbus_pos_x_ = pos_t[0];
    prev_canbus_pos_y_ = pos_t[1];
    prev_canbus_pos_z_ = pos_t[2];
    prev_canbus_world_x_ = pos_x;
    prev_canbus_world_y_ = pos_y;
    prev_canbus_world_z_ = pos_z;
    prev_canbus_patch_deg_ = patch_deg;
    prev_canbus_raw_yaw_rad_ = raw_yaw_rad;
    has_prev_canbus_pose_ = true;
  }

  static_cast<void>(chassis);
  return true;
}

bool E2EPlanner::ApplyRoutingHeadingTurn(
    std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
    const localization::LocalizationEstimate &localization,
    const canbus::Chassis &chassis) {
  if (routing_response == nullptr) {
    turn_type_ = TurnType::STRAIGHT;
    return true;
  }
  apollo::planning::PlanningCommand planning_command;
  if (routing_response->has_header()) {
    planning_command.mutable_header()->CopyFrom(routing_response->header());
  }
  planning_command.set_is_motion_command(true);
  planning_command.mutable_lane_follow_command()->CopyFrom(*routing_response);
  const bool is_new_route = e2e_map_->IsNewPlanningCommand(planning_command);
  if (is_new_route) {
    e2e_map_->UpdatePlanningCommand(planning_command);
    if (enable_routing_debug_log_ && !routing_debug_log_path_.empty()) {
      const double ts =
          localization.has_header() ? localization.header().timestamp_sec()
                                    : 0.0;
      int seq = 0;
      if (routing_response->has_header()) {
        seq = routing_response->header().sequence_num();
      }
      last_routing_debug_turn_ = TurnType::STRAIGHT;
      std::ostringstream line;
      line << "event=route_new"
           << " ts=" << std::fixed << std::setprecision(6) << ts
           << " seq=" << seq << " " << FormatRoutingResponseSummary(*routing_response);
      AppendRoutingDebugLine(routing_debug_log_path_, line.str());
    }
  }
  vehicle_state_.Update(localization, chassis);
  if (!e2e_map_->UpdateVehicleState(vehicle_state_.vehicle_state())) {
    turn_type_ = TurnType::STRAIGHT;
    if (enable_routing_debug_log_ && !routing_debug_log_path_.empty()) {
      const double ts =
          localization.has_header() ? localization.header().timestamp_sec()
                                    : 0.0;
      std::ostringstream line;
      line << "event=veh_state_fail ts=" << std::fixed << std::setprecision(6)
           << ts << " (map/route update failed; turn=STRAIGHT)"
           << " off_map_stop=" << (e2e_map_->IsOffMapStopRequired() ? 1 : 0)
           << " lateral_m=" << e2e_map_->OffMapLateralOffsetM();
      AppendRoutingDebugLine(routing_debug_log_path_, line.str());
    }
    return true;
  }
  double heading_diff = 0.0;
  if (!e2e_map_->GetForwardHeadingDiffUsingAdcWaypoint(
          vehicle_state_.vehicle_state(), turn_heading_lookahead_m_,
          heading_diff)) {
    turn_type_ = TurnType::STRAIGHT;
    if (enable_routing_debug_log_ && !routing_debug_log_path_.empty()) {
      const double ts =
          localization.has_header() ? localization.header().timestamp_sec()
                                    : 0.0;
      std::ostringstream line;
      line << "event=heading_diff_fail ts=" << std::fixed
           << std::setprecision(6) << ts;
      AppendRoutingDebugLine(routing_debug_log_path_, line.str());
    }
    return true;
  }
  const double thr_rad = turn_heading_diff_thr_deg_ * M_PI / 180.0;
  if (heading_diff > thr_rad) {
    turn_type_ = TurnType::TURN_LEFT;
  } else if (heading_diff < -thr_rad) {
    turn_type_ = TurnType::TURN_RIGHT;
  } else {
    turn_type_ = TurnType::STRAIGHT;
  }
  if (enable_routing_debug_log_ && !routing_debug_log_path_.empty()) {
    const double ts =
        localization.has_header() ? localization.header().timestamp_sec()
                                  : 0.0;
    const auto &vs = vehicle_state_.vehicle_state();
    const double x = vs.x();
    const double y = vs.y();
    const double yaw_deg = vs.heading() * 180.0 / M_PI;
    const double hd_deg = heading_diff * 180.0 / M_PI;
    std::ostringstream frame;
    frame << "event=frame ts=" << std::fixed << std::setprecision(6) << ts
          << " x=" << x << " y=" << y << " yaw_deg=" << yaw_deg
          << " heading_diff_deg=" << hd_deg
          << " lookahead_m=" << turn_heading_lookahead_m_
          << " turn=" << TurnTypeLabel(turn_type_)
          << " stop_dest=" << (e2e_map_->IsStopForDestination() ? 1 : 0)
          << " off_map_stop=" << (e2e_map_->IsOffMapStopRequired() ? 1 : 0)
          << " lateral_m=" << e2e_map_->OffMapLateralOffsetM();
    AppendRoutingDebugLine(routing_debug_log_path_, frame.str());
    if (turn_type_ != last_routing_debug_turn_) {
      std::ostringstream chg;
      chg << "event=turn_change ts=" << std::fixed << std::setprecision(6) << ts
          << " x=" << x << " y=" << y
          << " from=" << TurnTypeLabel(last_routing_debug_turn_)
          << " to=" << TurnTypeLabel(turn_type_)
          << " heading_diff_deg=" << hd_deg;
      AppendRoutingDebugLine(routing_debug_log_path_, chg.str());
      last_routing_debug_turn_ = turn_type_;
    }
  }
  return true;
}

bool E2EPlanner::RoutingResponsePreprocess(
    std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
    std::shared_ptr<localization::LocalizationEstimate> localization,
    std::shared_ptr<canbus::Chassis> chassis) {
  if (!routing_response ||
      !localization || !chassis) {
    turn_type_ = TurnType::STRAIGHT;
    return true;
  }
  return ApplyRoutingHeadingTurn(routing_response, *localization, *chassis);
}

bool E2EPlanner::RoutingResponsePreprocessCommandOnly(
    std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
    std::shared_ptr<localization::LocalizationEstimate> localization) {
  if (!routing_response ||
      !localization) {
    turn_type_ = TurnType::STRAIGHT;
    return true;
  }
  canbus::Chassis synthetic_chassis;
  FillSyntheticChassisFromLocalization(*localization, &synthetic_chassis);
  return ApplyRoutingHeadingTurn(routing_response, *localization,
                                 synthetic_chassis);
}

void E2EPlanner::BevEmbedding(base::BlobPtr<float> prev_bev_blob) {
  constexpr size_t kPrevBevElems = 10000u * 256u;
  const size_t nbytes = kPrevBevElems * sizeof(float);
#if USE_GPU == 1
  if (prev_bev_gpu_ == nullptr) {
    BASE_GPU_CHECK(
        cudaMalloc(reinterpret_cast<void **>(&prev_bev_gpu_), nbytes));
    BASE_GPU_CHECK(cudaMemset(prev_bev_gpu_, 0, nbytes));
  }
  prev_bev_blob->set_gpu_data(prev_bev_gpu_);
#else
  float *dst = prev_bev_blob->mutable_cpu_data();
  if (prev_bev_.size() >= kPrevBevElems) {
    std::memcpy(dst, prev_bev_.data(), nbytes);
  } else {
    std::memset(dst, 0, nbytes);
  }
#endif
}

E2EModelInputSpec E2EPlanner::InputSpec() const {
  E2EModelInputSpec spec;
  spec.num_cameras = 6;
  spec.resize_w = width_;
  spec.resize_h = height_;
  spec.crop_x = model_param_.crop().x();
  spec.crop_y = model_param_.crop().y();
  spec.crop_w = model_param_.crop().width();
  spec.crop_h = model_param_.crop().height();
  return spec;
}

void E2EPlanner::ConfigureLogPaths(const std::string &debug_stats_log_path,
                                   const std::string &io_dump_default_path) {
  if (!debug_stats_log_path.empty()) {
    debug_stats_log_path_ = debug_stats_log_path;
  }
  if (!io_dump_default_path.empty()) {
    io_dump_default_path_ = io_dump_default_path;
  }
}

void E2EPlanner::ConfigureRoutingDebugLog(bool enable,
                                          const std::string &path) {
  enable_routing_debug_log_ = enable;
  if (!path.empty()) {
    routing_debug_log_path_ = path;
  }
}

void E2EPlanner::SetOffMapGuardParams(bool enable, double lane_boundary_margin_m,
                                      double hdmap_search_radius_m) {
  if (e2e_map_ != nullptr) {
    e2e_map_->SetOffMapGuardParams(enable, lane_boundary_margin_m,
                                   hdmap_search_radius_m);
  }
}

void E2EPlanner::SetNoRoutingHoldStopEnabled(bool enable) {
  enable_no_routing_hold_stop_ = enable;
}

void E2EPlanner::RefreshOffMapGuardFromLocalization(
    const localization::LocalizationEstimate &localization,
    const canbus::Chassis *chassis) {
  if (e2e_map_ == nullptr) {
    return;
  }
  canbus::Chassis synthetic_chassis;
  const canbus::Chassis *chassis_ptr = chassis;
  if (chassis_ptr == nullptr) {
    FillSyntheticChassisFromLocalization(localization, &synthetic_chassis);
    chassis_ptr = &synthetic_chassis;
  }
  vehicle_state_.Update(localization, *chassis_ptr);
  e2e_map_->RefreshOffMapGuard(vehicle_state_.vehicle_state());
}

bool E2EPlanner::PackInputs(const E2EObservation &observation) {
  CameraFrame *frame = observation.frame;
  if (frame == nullptr || observation.localization == nullptr) {
    return false;
  }
  auto input_img_blob = Blob("image");
  auto input_prev_bev_blob = Blob("prev_bev");
  auto input_use_prev_bev_blob = Blob("use_prev_bev");
  auto input_lidar2img_blob = Blob("lidar2img");
  auto input_canbus_blob = Blob("can_bus");
  if (input_img_blob == nullptr || input_prev_bev_blob == nullptr ||
      input_use_prev_bev_blob == nullptr || input_lidar2img_blob == nullptr ||
      input_canbus_blob == nullptr) {
    AERROR << "VAD input blob missing; check vad.pb.txt tensor names";
    return false;
  }
  pack_timing_ = PlanTimingInfo();
  const auto image_t0 = std::chrono::steady_clock::now();
  if (!ImagePreprocess(frame, input_img_blob)) {
    return false;
  }
  const auto image_t1 = std::chrono::steady_clock::now();
  pack_timing_.image_pack_wall_ms =
      std::chrono::duration<double, std::milli>(image_t1 - image_t0).count();
  if (!ImageExtrinsicPreprocess(input_lidar2img_blob) ||
      !CanbusPreprocess(input_canbus_blob, observation.chassis,
                        observation.localization)) {
    return false;
  }
  // Diagnostic only: APOLLO_E2E_NO_PREV_BEV=1 disables the temporal BEV state
  // so single-frame detection quality can be measured without the can_bus
  // warp in the loop.
  static const bool disable_prev_bev = [] {
    const char *env = std::getenv("APOLLO_E2E_NO_PREV_BEV");
    return env != nullptr && env[0] != '\0' && env[0] != '0';
  }();
  if (first_frame_ || disable_prev_bev) {
    input_use_prev_bev_blob->mutable_cpu_data()[0] = 0;
    first_frame_ = false;
  } else {
    input_use_prev_bev_blob->mutable_cpu_data()[0] = 1;
  }
  BevEmbedding(input_prev_bev_blob);
  const auto pack_t1 = std::chrono::steady_clock::now();
  pack_timing_.metadata_pack_wall_ms =
      std::chrono::duration<double, std::milli>(pack_t1 - image_t1).count();
  return true;
}

bool E2EPlanner::Plan(CameraFrame *frame,
                      std::shared_ptr<apollo::routing::RoutingResponse>
                          routing_response,
                      std::shared_ptr<localization::LocalizationEstimate> localization,
                      std::shared_ptr<canbus::Chassis> chassis,
                      const E2EOfflineVisInput *offline_vis,
                      PlanTimingInfo *timing_out) {
  if (frame == nullptr) {
    AERROR << "camera message is null!";
    return false;
  }

  if (localization == nullptr) {
    AERROR << "localization message is null!";
    return false;
  }

  const bool has_routing_response = (routing_response != nullptr);
  const bool has_chassis = (chassis != nullptr);

  // Off-map is owned by E2ESceneGuard. Do not query the HD map again here.

  // Driving command is observation.command, computed by E2ESceneGuard.
  static_cast<void>(has_routing_response);
  static_cast<void>(has_chassis);
  static_cast<void>(routing_response);
  static_cast<void>(chassis);

  const auto t_pre0 = std::chrono::steady_clock::now();
  const auto t_infer0 = t_pre0;
#if USE_GPU == 1
  if (gpu_timing_enabled_) {
    BASE_GPU_CHECK(cudaEventRecord(inference_start_, 0));
  }
#endif
  if (!RunEngine()) {
    AERROR << "Inference engine failed";
    return false;
  }
  const auto t_enqueue1 = std::chrono::steady_clock::now();
#if USE_GPU == 1
  // SingleBatchInference enqueues on a cudaStreamCreate (blocking) stream.
  // The legacy default stream waits for it, just as the first output memcpy
  // did before. A blocking event sleeps instead of spin-waiting on that
  // memcpy, and attributes actual GPU execution to infer_ms, not postprocess.
  if (gpu_timing_enabled_) {
    // This default-stream span encloses the blocking inference stream. It
    // includes enqueue/transfer gaps; it is NOT a TensorRT kernel-only profile.
    BASE_GPU_CHECK(cudaEventRecord(inference_stop_, 0));
  }
  auto wait_status = cudaEventRecord(inference_done_, 0);
  if (wait_status == cudaSuccess) {
    wait_status = cudaEventSynchronize(inference_done_);
  }
  if (wait_status != cudaSuccess) {
    AERROR << "VAD inference completion failed: "
           << cudaGetErrorString(wait_status);
    return false;
  }
#endif
  const auto t_infer1 = std::chrono::steady_clock::now();

  // Outputs
  auto bev_embed = Blob("bev_embed");
  auto output_obj_class = Blob("obj_outputs_class");
  auto output_obj_coord = Blob("obj_outputs_coord");
  auto output_obj_traj_class = Blob("obj_outputs_traj_class");
  auto output_traj = Blob("obj_outputs_traj");
  auto output_map_class = Blob("map_outputs_class");
  auto output_map_pts_coord = Blob("map_outputs_pts_coord");
  auto output_ego_traj = Blob("outputs_ego_trajs");
  if (bev_embed == nullptr || output_obj_class == nullptr ||
      output_obj_coord == nullptr || output_obj_traj_class == nullptr ||
      output_traj == nullptr || output_map_class == nullptr ||
      output_map_pts_coord == nullptr || output_ego_traj == nullptr ||
      bev_embed->count() <= 0) {
    AERROR << "VAD output blob missing or empty";
    return false;
  }

  constexpr size_t kPrevBevElems = 10000u * 256u;
  const size_t kPrevBevBytes = kPrevBevElems * sizeof(float);
  // Only element 0 feeds the temporal-state guard; do not pull the whole
  // 10.24 MB bev_embed tensor back to host for it.
  const bool bev_has_nan = !std::isfinite(ReadBlobFirstElement(bev_embed));
  if (bev_has_nan) {
    if (!bev_nan_reported_) {
      AWARN << "[E2E_SAFETY] BEV embedding contains NaN/Inf, resetting temporal "
               "state (hold-stop not forced; check planning trajectory)";
      bev_nan_reported_ = true;
    }
    first_frame_ = true;
  } else {
    bev_nan_reported_ = false;
  }
#if USE_GPU == 1
  if (!bev_has_nan &&
      bev_embed->count() >= static_cast<int>(kPrevBevElems)) {
    if (prev_bev_gpu_ == nullptr) {
      BASE_GPU_CHECK(
          cudaMalloc(reinterpret_cast<void **>(&prev_bev_gpu_), kPrevBevBytes));
    }
    BASE_GPU_CHECK(cudaMemcpy(prev_bev_gpu_, bev_embed->mutable_gpu_data(),
                              kPrevBevBytes, cudaMemcpyDeviceToDevice));
    prev_bev_gpu_ready_ = true;
  } else {
    AERROR << "bev_embed count " << bev_embed->count()
           << " < expected " << kPrevBevElems << ", prev_bev not updated";
  }
#else
  const float *bec_embedding_ptr = bev_embed->cpu_data();
  if (!bev_has_nan &&
      bev_embed->count() >= static_cast<int>(kPrevBevElems)) {
    prev_bev_.assign(bec_embedding_ptr,
                       bec_embedding_ptr + kPrevBevElems);
  } else {
    prev_bev_.clear();
    AERROR << "bev_embed count " << bev_embed->count()
           << " < expected " << kPrevBevElems << ", prev_bev not updated";
  }
#endif

  // Fetch only tensors needed by the decoder, once. This separates their
  // device-to-host copies from the CPU decoder, rather than mislabelling the
  // first cpu_data() synchronization as CPU decode time.
  output_obj_class->cpu_data();
  output_obj_coord->cpu_data();
  output_obj_traj_class->cpu_data();
  output_traj->cpu_data();
  output_ego_traj->cpu_data();
  const auto t_sync1 = std::chrono::steady_clock::now();
  // Dedicated map threshold from model config (vad.pb.txt).
  const float map_conf_thr = MapScoreThreshold(model_param_);
  constexpr int kObjTopK = 100;
  const float agent_score_thr = AgentScoreThreshold(model_param_);

  DecodeStats decode_stats;
  DecodeObjectsSigmoidTopK(
      output_obj_coord, output_obj_class, output_obj_traj_class, output_traj,
      output_ego_traj, types_, turn_type_, kObjTopK, agent_score_thr,
      &frame->detected_objects, &frame->trajectory, &decode_stats);
  const auto t_decode1 = std::chrono::steady_clock::now();
  if (const char *decode_dump_path = DecodeDumpPath(); decode_dump_path != nullptr) {
    AppendDecodeDumpLine(decode_dump_path, frame->frame_id, frame->timestamp,
                         decode_stats);
  }

  std::vector<int> ms = output_map_class->shape();
  int nmap = 100;
  int nmc = 3;
  int npt = 20;
  if (ms.size() == 3) {
    nmap = ms[1];
    nmc = ms[2];
  } else if (ms.size() == 2) {
    nmap = ms[0];
    nmc = ms[1];
  }
  std::vector<int> ps = output_map_pts_coord->shape();
  if (ps.size() == 4) {
    nmap = std::max(nmap, ps[1]);
    npt = ps[2];
  } else if (ps.size() == 3) {
    npt = ps[1];
  }

  if (enable_debug_log_) {
    auto dbg_inputs = model_param_.info().inputs();
    // Only prev_bev[0] is printed; avoid the 10.24 MB D2H of the input tensor.
    const float prev_bev0_debug =
        ReadBlobFirstElement(Blob(dbg_inputs[1].name()));
    const auto img_data_ptr = Blob(dbg_inputs[0].name())->cpu_data();
    const auto lidar2img_data_ptr = Blob(dbg_inputs[4].name())->cpu_data();
    const auto canbus_data_ptr = Blob(dbg_inputs[3].name())->cpu_data();
    const auto obj_class_ptr = output_obj_class->cpu_data();
    const auto obj_coord_ptr = output_obj_coord->cpu_data();
    const auto map_class_ptr = output_map_class->cpu_data();
    const auto map_pts_ptr = output_map_pts_coord->cpu_data();
    const int obj_class_cnt = output_obj_class->count();
    const int obj_coord_cnt = output_obj_coord->count();
    const int map_class_cnt = output_map_class->count();
    const int map_pts_cnt = output_map_pts_coord->count();
    const FloatStats obj_class_st = ComputeStats(obj_class_ptr, obj_class_cnt);
    const FloatStats obj_coord_st = ComputeStats(obj_coord_ptr, obj_coord_cnt);
    const FloatStats map_class_st = ComputeStats(map_class_ptr, map_class_cnt);
    const FloatStats map_pts_st = ComputeStats(map_pts_ptr, map_pts_cnt);
    std::ostringstream ds;
    ds << std::fixed << std::setprecision(6)
       << "frame_id=" << frame->frame_id << " ts=" << frame->timestamp
       << " use_prev_bev=" << Blob(dbg_inputs[2].name())->cpu_data()[0]
       << " prev_bev0=" << prev_bev0_debug
       << " img0_7=[" << img_data_ptr[0] << "," << img_data_ptr[1] << ","
       << img_data_ptr[2] << "," << img_data_ptr[3] << "," << img_data_ptr[4]
       << "," << img_data_ptr[5] << "," << img_data_ptr[6] << ","
       << img_data_ptr[7] << "]"
       << " lidar2img0_2=[" << lidar2img_data_ptr[0] << ","
       << lidar2img_data_ptr[1] << "," << lidar2img_data_ptr[2] << "]"
       << " canbus0_2=[" << canbus_data_ptr[0] << "," << canbus_data_ptr[1]
       << "," << canbus_data_ptr[2] << "]"
       << " obj_class_shape=" << JoinShape(output_obj_class->shape())
       << " obj_coord_shape=" << JoinShape(output_obj_coord->shape())
       << " output_names=[bev_embed,obj_outputs_class,obj_outputs_coord,"
          "obj_outputs_traj_class,obj_outputs_traj,map_outputs_class,"
          "map_outputs_pts_coord,outputs_ego_trajs]"
       << " bev_embed_first=" << FirstValues(bev_embed->cpu_data(), bev_embed->count(), 4)
       << " obj_class_first=" << FirstValues(obj_class_ptr, obj_class_cnt, 8)
       << " obj_coord_first=" << FirstValues(obj_coord_ptr, obj_coord_cnt, 8)
       << " traj_class_first="
       << FirstValues(output_obj_traj_class->cpu_data(),
                      output_obj_traj_class->count(), 8)
       << " traj_first=" << FirstValues(output_traj->cpu_data(), output_traj->count(), 8)
       << " obj_class_stats(min/max/nan/inf)=" << obj_class_st.min << "/"
       << obj_class_st.max << "/" << obj_class_st.nan_count << "/"
       << obj_class_st.inf_count
       << " obj_coord_stats(min/max/nan/inf)=" << obj_coord_st.min << "/"
       << obj_coord_st.max << "/" << obj_coord_st.nan_count << "/"
       << obj_coord_st.inf_count
       << " map_cls_shape=" << JoinShape(ms)
       << " map_pts_shape=" << JoinShape(ps)
       << " map_cls_first=" << FirstValues(map_class_ptr, map_class_cnt, 8)
       << " map_pts_first=" << FirstValues(map_pts_ptr, map_pts_cnt, 8)
       << " turn_type=" << TurnTypeLabel(turn_type_)
       << " ego_traj_all="
       << FirstValues(output_ego_traj->cpu_data(), output_ego_traj->count(), 36)
       << " map_cls_stats(min/max/nan/inf)=" << map_class_st.min << "/"
       << map_class_st.max << "/" << map_class_st.nan_count << "/"
       << map_class_st.inf_count
       << " map_pts_stats(min/max/nan/inf)=" << map_pts_st.min << "/"
       << map_pts_st.max << "/" << map_pts_st.nan_count << "/"
       << map_pts_st.inf_count
       << " decode_mode=sigmoid_per_query"
       << " canbus_mode="
       << (DebugLocalCanbus() ? "legacy_local_xy" : "vad_temporal")
       << " score_thr=" << agent_score_thr
       << " obj_kept=" << frame->detected_objects.size()
       << " top_obj_scores=" << TopObjectScores(frame->detected_objects, 10)
       << " obj_sigmoid_top8=" << SigmoidTopK(obj_class_ptr, obj_class_cnt, 8)
       << " map_thr=" << map_conf_thr
       << " map_pass=" << CountMapPass(output_map_class, nmap, nmc, map_conf_thr)
       << " map_sigmoid_top8=" << SigmoidTopK(map_class_ptr, map_class_cnt, 8)
       << " nmap=" << nmap << " nmc=" << nmc << " npt=" << npt;
    AppendDebugLine(debug_stats_log_path_, ds.str());

    auto lidar_blob = Blob(dbg_inputs[4].name());
    auto canbus_blob = Blob(dbg_inputs[3].name());
    AppendE2eIoDumpJsonl(frame->frame_id, frame->timestamp,
                         lidar_blob->cpu_data(), lidar_blob->count(),
                         canbus_blob->cpu_data(), canbus_blob->count(),
                         frame->detected_objects, 10, io_dump_default_path_);
  }

  if (offline_vis != nullptr && offline_vis->save_visualization) {
    E2ETrainingStyleVisualizer::SaveAll(
        *offline_vis, frame->detected_objects, frame->trajectory,
        output_map_class, output_map_pts_coord, nmap, nmc, npt, map_conf_thr,
        agent_score_thr,
        lidar2img_.data(), turn_type_);
  }

  // Diagnostic only: objects in the model frame (before Nuscenes2Apollo), so
  // they can be compared with raw lidar points without any pose coupling.
  if (const char *obj_dump = std::getenv("APOLLO_E2E_OBJ_DUMP");
      obj_dump != nullptr && obj_dump[0] != '\0' && obj_dump[0] != '0') {
    const std::string obj_dump_path =
        (std::string(obj_dump) == "1")
            ? std::string("e2e_log/e2e_obj_dump.jsonl")
            : std::string(obj_dump);
    std::ostringstream j;
    j << "{\"tag\":\"det\",\"ts\":" << std::fixed << std::setprecision(6)
      << frame->timestamp << ",\"frame\":" << frame->frame_id << ",\"objs\":[";
    for (size_t i = 0; i < frame->detected_objects.size(); ++i) {
      const auto &obj = frame->detected_objects[i];
      if (i > 0) {
        j << ",";
      }
      if (obj == nullptr) {
        j << "null";
        continue;
      }
      j << "{\"type\":" << static_cast<int>(obj->type)
        << ",\"sub\":" << static_cast<int>(obj->sub_type)
        << ",\"x\":" << obj->center.x() << ",\"y\":" << obj->center.y()
        << ",\"z\":" << obj->center.z()
        << ",\"sx\":" << obj->size.x() << ",\"sy\":" << obj->size.y()
        << ",\"sz\":" << obj->size.z()
        << ",\"theta\":" << obj->theta
        << ",\"conf\":" << obj->confidence << "}";
    }
    j << "]}";
    AppendDebugLine(obj_dump_path, j.str());
  }

  Nuscenes2Apollo(&frame->detected_objects);

  const auto t_post1 = std::chrono::steady_clock::now();
  if (timing_out != nullptr) {
    *timing_out = pack_timing_;
#if USE_GPU == 1
    if (gpu_timing_enabled_) {
      float elapsed = 0.0f;
      BASE_GPU_CHECK(cudaEventElapsedTime(&elapsed, inference_start_,
                                          inference_stop_));
      timing_out->inference_gpu_span_ms = elapsed;
      // CPU reference packing records no image events.
      if (image_timing_recorded_) {
        BASE_GPU_CHECK(cudaEventElapsedTime(&elapsed, image_preprocess_start_,
                                            image_preprocess_stop_));
        timing_out->image_pack_gpu_ms = elapsed;
      }
    }
#endif
    timing_out->preprocess_ms =
        std::chrono::duration<double, std::milli>(t_infer0 - t_pre0).count();
    timing_out->infer_ms =
        std::chrono::duration<double, std::milli>(t_infer1 - t_infer0).count();
    timing_out->postprocess_ms =
        std::chrono::duration<double, std::milli>(t_post1 - t_infer1).count();
    timing_out->engine_enqueue_wall_ms =
        std::chrono::duration<double, std::milli>(t_enqueue1 - t_infer0).count();
    timing_out->gpu_completion_wait_ms =
        std::chrono::duration<double, std::milli>(t_infer1 - t_enqueue1).count();
    timing_out->output_fetch_wall_ms =
        std::chrono::duration<double, std::milli>(t_sync1 - t_infer1).count();
    timing_out->decode_wall_ms =
        std::chrono::duration<double, std::milli>(t_decode1 - t_sync1).count();
  }
  return true;
}

// Coordinate transform: nuScenes LiDAR (y-forward, x-right, z-up)
//                     → Apollo  LiDAR  (x-forward, y-left,  z-up)
// so that CameraToWorldCoor(lidar2world) can correctly map to world frame.
//   apollo_x =  nus_y   (Apollo forward = nuScenes forward)
//   apollo_y = -nus_x   (Apollo left    = -(nuScenes right))
//   apollo_z =  nus_z
//   theta_apollo = theta_nus - π/2
bool E2EPlanner::Nuscenes2Apollo(
    std::vector<base::ObjectPtr> *objects) {
  ACHECK(objects != nullptr);
  for (auto &obj : *objects) {
    // Rotate center
    double cx = obj->center(0);
    double cy = obj->center(1);
    obj->center(0) =  cy;   // apollo_x = nus_y
    obj->center(1) = -cx;   // apollo_y = -nus_x

    // Rotate local_center (used by CameraToWorldCoor)
    float lx = obj->camera_supplement.local_center[0];
    float ly = obj->camera_supplement.local_center[1];
    obj->camera_supplement.local_center[0] =  ly;
    obj->camera_supplement.local_center[1] = -lx;

    // Rotate heading
    obj->theta = obj->theta - static_cast<float>(M_PI / 2.0);
    while (obj->theta < -M_PI) obj->theta += 2.0f * static_cast<float>(M_PI);
    while (obj->theta >  M_PI) obj->theta -= 2.0f * static_cast<float>(M_PI);
    obj->direction[0] = cosf(obj->theta);
    obj->direction[1] = sinf(obj->theta);
    obj->direction[2] = 0;

    // Rotate predicted trajectory drops
    for (int i = 0; i < 6; ++i) {
      double dx = obj->drops[i](0);
      double dy = obj->drops[i](1);
      obj->drops[i](0) =  dy;
      obj->drops[i](1) = -dx;
    }
  }
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::perception::camera::E2EPlanner,
                                     apollo::perception::camera::BaseE2EModel)
