/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#pragma once

#include <array>

namespace apollo {
namespace perception {
namespace camera {
namespace flowad {

// FlowAD stage-2 tensor geometry. These are the only numbers shared between
// calibration, image packing, metadata packing and decode; they describe the
// exported ONNX graph and must change together with it.

constexpr int kNumCameras = 6;
// Rig image is resized to 704x396 and the model sees rows [140, 396).
constexpr int kModelWidth = 704;
constexpr int kModelHeight = 256;
constexpr int kResizedHeight = 396;
constexpr int kCropY = 140;

constexpr int kNumQueries = 900;
constexpr int kNumClasses = 10;
constexpr int kNumPlanModes = 6;
constexpr int kPlanSteps = 6;
constexpr int kMotionModes = 6;
constexpr int kMotionSteps = 12;

// Ego plan: 6 steps at 0.5 s. Agent futures: 100 points at 0.05 s, resampled
// by the common runtime according to the declaration in E2EPlanOutput.
constexpr double kPlanStepSeconds = 0.5;
constexpr double kAgentFutureDtS = 0.05;
constexpr int kAgentFuturePoints = 100;

constexpr std::array<float, 3> kImageMean = {123.675f, 116.28f, 103.53f};
constexpr std::array<float, 3> kImageInvStd = {
    1.0f / 58.395f, 1.0f / 57.12f, 1.0f / 57.375f};

}  // namespace flowad
}  // namespace camera
}  // namespace perception
}  // namespace apollo
