/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#pragma once

#include <array>

#include "Eigen/Core"
#include "Eigen/Geometry"

#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/engine/inference_engine.h"

namespace apollo {
namespace perception {
namespace camera {

// FlowAD's temporal contract is explicit: ten input/output tensor pairs that
// the network feeds back device-to-device, plus the pose/timestamp metadata
// that anchors them. This unit owns both, because the reset policy and the
// metadata must agree; it does not know how the images are packed or how the
// outputs are decoded.
class FlowADTemporalState {
 public:
  FlowADTemporalState() = default;
  ~FlowADTemporalState() = default;

  // Training's 18-float world-model condition is ego->global, not the
  // rebased lidar->global transform used to project temporal anchors.
  // Packs position, wxyz ego-FLU orientation, ego-frame accel/rate/velocity,
  // yaw radians and yaw degrees. A finite Apollo heading is authoritative;
  // orientation is the RFU->ENU fallback. Missing motion fields remain zero.
  static bool BuildEgoPose(const localization::Pose& pose,
                          std::array<float, 18>* condition);

  // Decides continuity for this frame, zeroes the bank when continuity broke,
  // and fills every non-image input of the model.
  bool PackMetadata(const E2EObservation& observation,
                    const std::array<float, 96>& lidar2img,
                    InferenceEngine* engine);

  // Copies the ten *_out tensors into their matching inputs on the device.
  bool CopyStateToInputs(InferenceEngine* engine);

  // Makes this frame the anchor of the next one. Only after a full success.
  void CommitFrame(const E2EObservation& observation);

  // A failed step may have updated only part of the bank. The next metadata
  // pack zeroes the whole state rather than reusing a mixture.
  void Invalidate();

  bool reset_for_frame() const { return reset_for_frame_; }

 private:
  void ResetBank(InferenceEngine* engine);

  bool first_frame_ = true;
  bool reset_for_frame_ = false;
  double session_t0_ = 0.0;
  double prev_timestamp_ = 0.0;
  Eigen::Matrix4d prev_global_ = Eigen::Matrix4d::Identity();
  Eigen::Vector3d pose_origin_ = Eigen::Vector3d::Zero();
  bool has_pose_origin_ = false;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
