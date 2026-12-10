/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#include "modules/e2e/planners/flowad/state/flowad_temporal_state.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>

#include "cyber/common/log.h"
#include "modules/e2e/planners/flowad/inference/flowad_spec.h"
#include "modules/perception/common/base/blob.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

using BlobPtr = std::shared_ptr<base::Blob<float>>;

// FlowAD/SparseDrive uses x-right, y-forward in its world frame; Apollo uses
// x-forward, y-left.
Eigen::Matrix4d PoseToModelGlobal(double x, double y, double z, double heading,
                                  const Eigen::Vector3d& origin) {
  const Eigen::Matrix3d world_from_apollo =
      Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Matrix3d apollo_from_model;
  apollo_from_model << 0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0;
  const Eigen::Matrix3d world_from_model =
      world_from_apollo * apollo_from_model;
  Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
  result.topLeftCorner<3, 3>() = world_from_model;
  result.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z) - origin;
  return result;
}

bool IsFiniteMatrix(const Eigen::Matrix4d& matrix) {
  return matrix.array().isFinite().all();
}

void CopyMatrixToBlob(const Eigen::Matrix4d& matrix, const BlobPtr& blob) {
  float* dst = blob->mutable_cpu_data();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      dst[r * 4 + c] = static_cast<float>(matrix(r, c));
    }
  }
}

double IsFiniteOrZero(double value) {
  return std::isfinite(value) ? value : 0.0;
}

// Apollo geometry proto declares nan as the default for Point3D components, so
// an unset component reads as NaN, not zero. Training's ego_status keeps
// missing motion at zero; substitute there instead of failing the whole frame.
Eigen::Vector3d PointToVector(const apollo::common::Point3D& v) {
  return Eigen::Vector3d(IsFiniteOrZero(v.x()), IsFiniteOrZero(v.y()),
                         IsFiniteOrZero(v.z()));
}

// Use the vehicle heading when it is present because Apollo's heading is the
// FLU direction consumed by the runtime. Localization.orientation is an IMU
// RFU->ENU quaternion and is only the fallback; keeping one priority here is
// important because T_global and ego_pose must describe the same orientation.
bool BuildWorldFromEgo(const localization::Pose& pose,
                       Eigen::Quaterniond* world_from_ego) {
  if (world_from_ego == nullptr) return false;
  if (pose.has_heading() && std::isfinite(pose.heading())) {
    *world_from_ego = Eigen::Quaterniond(
        Eigen::AngleAxisd(pose.heading(), Eigen::Vector3d::UnitZ()));
    return true;
  }
  if (!pose.has_orientation()) return false;
  const auto& o = pose.orientation();
  const double qx = IsFiniteOrZero(o.qx());
  const double qy = IsFiniteOrZero(o.qy());
  const double qz = IsFiniteOrZero(o.qz());
  double qw = o.qw();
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
  // Apollo Pose.orientation is IMU RFU->ENU; FlowAD's ego frame is FLU.
  const Eigen::Quaterniond imu_from_ego(
      Eigen::AngleAxisd(M_PI * 0.5, Eigen::Vector3d::UnitZ()));
  *world_from_ego = world_from_imu * imu_from_ego;
  world_from_ego->normalize();
  return world_from_ego->coeffs().allFinite();
}

}  // namespace

bool FlowADTemporalState::BuildEgoPose(
    const localization::Pose& pose, std::array<float, 18>* condition) {
  if (condition == nullptr || !pose.has_position()) return false;
  condition->fill(0.0f);
  auto& dst = *condition;
  // Match get_ego_poses(): absolute ego position. Only the separate T_global*
  // anchor transforms are rebased for float32 precision.
  dst[0] = static_cast<float>(pose.position().x());
  dst[1] = static_cast<float>(pose.position().y());
  dst[2] = static_cast<float>(pose.position().z());
  Eigen::Quaterniond world_from_ego;
  if (!BuildWorldFromEgo(pose, &world_from_ego)) return false;
  // pyquaternion's numpy representation is w,x,y,z, not protobuf field order.
  dst[3] = static_cast<float>(world_from_ego.w());
  dst[4] = static_cast<float>(world_from_ego.x());
  dst[5] = static_cast<float>(world_from_ego.y());
  dst[6] = static_cast<float>(world_from_ego.z());
  const auto world_to_ego = [&](const apollo::common::Point3D& v)
      -> Eigen::Vector3d {
    return world_from_ego.conjugate() * PointToVector(v);
  };
  const auto vrf_to_ego = [](const apollo::common::Point3D& v)
      -> Eigen::Vector3d {
    const Eigen::Vector3d flu = PointToVector(v);
    return Eigen::Vector3d(flu.y(), -flu.x(), flu.z());
  };
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();
  Eigen::Vector3d rate = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  if (pose.has_linear_acceleration_vrf()) {
    accel = vrf_to_ego(pose.linear_acceleration_vrf());
  } else if (pose.has_linear_acceleration()) {
    accel = world_to_ego(pose.linear_acceleration());
  }
  if (pose.has_angular_velocity_vrf()) {
    rate = vrf_to_ego(pose.angular_velocity_vrf());
  } else if (pose.has_angular_velocity()) {
    rate = world_to_ego(pose.angular_velocity());
  }
  if (pose.has_linear_velocity()) {
    velocity = world_to_ego(pose.linear_velocity());
  }
  for (int i = 0; i < 3; ++i) {
    dst[7 + i] = static_cast<float>(accel[i]);
    dst[10 + i] = static_cast<float>(rate[i]);
    dst[13 + i] = static_cast<float>(velocity[i]);
  }
  const Eigen::Matrix3d rotation = world_from_ego.toRotationMatrix();
  double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  if (yaw < 0.0) yaw += 2.0 * M_PI;
  dst[16] = static_cast<float>(yaw);
  dst[17] = static_cast<float>(yaw * 180.0 / M_PI);
  return std::all_of(dst.begin(), dst.end(), [](float v) {
    return std::isfinite(v);
  });
}

void FlowADTemporalState::ResetBank(InferenceEngine* engine) {
#if USE_GPU == 1
  static const std::array<const char*, 10> kStateNames = {
      "cached_feature",   "cached_anchor",    "prev_bank_confidence",
      "ins_feat_queue",   "ins_anchor_queue", "ins_period",
      "ego_feat_queue",   "ego_anchor_queue", "ego_period",
      "prev_ego_status"};
  for (const char* name : kStateNames) {
    const BlobPtr blob = engine == nullptr ? nullptr : engine->Blob(name);
    if (blob == nullptr ||
        cudaMemset(blob->mutable_gpu_data(), 0,
                   blob->count() * sizeof(float)) != cudaSuccess) {
      AERROR << "FlowAD: failed to reset state tensor " << name;
    }
  }
#else
  (void)engine;
#endif
}

bool FlowADTemporalState::PackMetadata(
    const E2EObservation& observation,
    const std::array<float, 96>& lidar2img, InferenceEngine* engine) {
  if (engine == nullptr || observation.frame == nullptr ||
      observation.localization == nullptr ||
      !observation.localization->has_pose() ||
      !observation.localization->pose().has_position()) {
    AERROR << "FlowAD: localization pose is unavailable";
    return false;
  }
  const auto& loc = *observation.localization;
  const auto& pose = loc.pose();
  const auto& pos = pose.position();
  if (!std::isfinite(pos.x()) || !std::isfinite(pos.y()) ||
      !std::isfinite(pos.z())) {
    AERROR << "FlowAD: localization position is non-finite";
    return false;
  }
  Eigen::Quaterniond world_from_ego;
  if (!BuildWorldFromEgo(pose, &world_from_ego)) {
    AERROR << "FlowAD: localization orientation/heading is unavailable";
    return false;
  }
  const double heading = std::atan2(
      world_from_ego.toRotationMatrix()(1, 0),
      world_from_ego.toRotationMatrix()(0, 0));
  const double timestamp = observation.frame->timestamp;
  if (!has_pose_origin_) {
    pose_origin_ = Eigen::Vector3d(pos.x(), pos.y(), pos.z());
    has_pose_origin_ = true;
  }
  if (session_t0_ <= 0.0) {
    session_t0_ = timestamp;
  }
  const double current_time = timestamp - session_t0_;
  reset_for_frame_ =
      first_frame_ || (prev_timestamp_ > 0.0 && timestamp <= prev_timestamp_) ||
      (prev_timestamp_ > 0.0 && timestamp - prev_timestamp_ > 2.0);
  if (reset_for_frame_) {
    ResetBank(engine);
  }
  const Eigen::Matrix4d current_global =
      PoseToModelGlobal(pos.x(), pos.y(), pos.z(), heading, pose_origin_);
  const Eigen::Matrix4d previous_global =
      reset_for_frame_ ? current_global : prev_global_;
  if (!IsFiniteMatrix(current_global) || !IsFiniteMatrix(previous_global)) {
    AERROR << "FlowAD: non-finite global pose";
    return false;
  }

  const BlobPtr projection = engine->Blob("projection_mat");
  const BlobPtr image_wh = engine->Blob("image_wh");
  const BlobPtr timestamp_blob = engine->Blob("timestamp");
  const BlobPtr prev_timestamp_blob = engine->Blob("prev_timestamp");
  const BlobPtr ego_pose = engine->Blob("ego_pose");
  const BlobPtr t_global = engine->Blob("T_global");
  const BlobPtr t_global_inv = engine->Blob("T_global_inv");
  const BlobPtr prev_t_global = engine->Blob("prev_T_global");
  if (!projection || !image_wh || !timestamp_blob || !prev_timestamp_blob ||
      !ego_pose || !t_global || !t_global_inv || !prev_t_global) {
    AERROR << "FlowAD: metadata input blob is missing";
    return false;
  }
  std::memcpy(projection->mutable_cpu_data(), lidar2img.data(),
              lidar2img.size() * sizeof(float));
  float* wh = image_wh->mutable_cpu_data();
  for (int cam = 0; cam < flowad::kNumCameras; ++cam) {
    wh[cam * 2] = static_cast<float>(flowad::kModelWidth);
    wh[cam * 2 + 1] = static_cast<float>(flowad::kModelHeight);
  }
  timestamp_blob->mutable_cpu_data()[0] = static_cast<float>(current_time);
  prev_timestamp_blob->mutable_cpu_data()[0] = static_cast<float>(
      reset_for_frame_ ? current_time - 3.0 : prev_timestamp_ - session_t0_);
  CopyMatrixToBlob(current_global, t_global);
  CopyMatrixToBlob(current_global.inverse(), t_global_inv);
  CopyMatrixToBlob(previous_global, prev_t_global);
  std::array<float, 18> condition;
  if (!BuildEgoPose(pose, &condition)) {
    AERROR << "FlowAD: invalid ego_pose world-model condition";
    return false;
  }
  std::copy(condition.begin(), condition.end(), ego_pose->mutable_cpu_data());
  AINFO_EVERY(30) << "[FLOWAD_EGO] global_xyz=" << condition[0] << ","
                 << condition[1] << "," << condition[2] << " ego_wxyz="
                 << condition[3] << "," << condition[4] << ","
                 << condition[5] << "," << condition[6] << " ego_vel="
                 << condition[13] << "," << condition[14] << ","
                 << condition[15] << " yaw_deg=" << condition[17];
  return true;
}

bool FlowADTemporalState::CopyStateToInputs(InferenceEngine* engine) {
  if (engine == nullptr) {
    return false;
  }
#if USE_GPU == 1
  struct StatePair {
    const char* input;
    const char* output;
    size_t bytes;
  };
  const std::array<StatePair, 10> pairs = {{
      {"cached_feature", "cached_feature_out", 600u * 256u * 4u},
      {"cached_anchor", "cached_anchor_out", 600u * 11u * 4u},
      {"prev_bank_confidence", "bank_confidence_out", 600u * 4u},
      {"ins_feat_queue", "ins_feat_queue_out", 4u * 900u * 256u * 4u},
      {"ins_anchor_queue", "ins_anchor_queue_out", 4u * 900u * 11u * 4u},
      {"ins_period", "ins_period_out", 900u * 4u},
      {"ego_feat_queue", "ego_feat_queue_out", 4u * 256u * 4u},
      {"ego_anchor_queue", "ego_anchor_queue_out", 4u * 11u * 4u},
      {"ego_period", "ego_period_out", 4u},
      {"prev_ego_status", "prev_ego_status_out", 10u * 4u}}};
  for (const auto& pair : pairs) {
    const BlobPtr input = engine->Blob(pair.input);
    const BlobPtr output = engine->Blob(pair.output);
    if (!input || !output ||
        cudaMemcpy(input->mutable_gpu_data(), output->gpu_data(), pair.bytes,
                   cudaMemcpyDeviceToDevice) != cudaSuccess) {
      AERROR << "FlowAD: failed to feed temporal state " << pair.output;
      return false;
    }
  }
#endif
  return true;
}

void FlowADTemporalState::CommitFrame(const E2EObservation& observation) {
  if (observation.frame != nullptr) {
    prev_timestamp_ = observation.frame->timestamp;
  }
  // The current T_global was already written to the input. Keep a host copy
  // for the next frame's anchor projection.
  const auto& loc = observation.localization;
  if (loc != nullptr && loc->has_pose() && loc->pose().has_position()) {
    const auto& p = loc->pose();
    Eigen::Quaterniond world_from_ego;
    if (BuildWorldFromEgo(p, &world_from_ego)) {
      const double heading = std::atan2(
          world_from_ego.toRotationMatrix()(1, 0),
          world_from_ego.toRotationMatrix()(0, 0));
      prev_global_ = PoseToModelGlobal(p.position().x(), p.position().y(),
                                       p.position().z(), heading, pose_origin_);
    }
  }
  first_frame_ = false;
  reset_for_frame_ = false;
}

void FlowADTemporalState::Invalidate() {
  first_frame_ = true;
  reset_for_frame_ = false;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
