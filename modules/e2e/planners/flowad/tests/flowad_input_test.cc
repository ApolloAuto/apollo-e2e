// FlowAD geometry contract only: no model, replay or control.
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "cyber/cyber.h"
#include "modules/e2e/planners/flowad/input/flowad_input.h"
#include "modules/e2e/planners/flowad/input/flowad_rig_calibration.h"
#include "modules/e2e/planners/flowad/inference/flowad_spec.h"
#include "modules/e2e/planners/flowad/state/flowad_temporal_state.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void CheckNear(double actual, double expected) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-4) {
    throw std::runtime_error("projection does not match resize then pixel crop");
  }
}

// Independent reference: project with the published rig calibration, divide
// by depth, THEN resize/crop in 2D. It must equal projecting with the matrix
// handed to the model. In particular the 140-pixel shift must not shrink to
// 140/depth for distant objects.
void CheckPixelTransform(const float* actual, const std::array<double, 16>& raw,
                         const std::array<double, 4>& point) {
  std::array<double, 4> before{}, after{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      before[row] += raw[row * 4 + col] * point[col];
      after[row] += actual[row * 4 + col] * point[col];
    }
  }
  Check(before[2] > 0, "test point is behind its camera");
  CheckNear(after[2], before[2]);
  CheckNear(after[3], before[3]);
  CheckNear(after[0] / after[2],
            (before[0] / before[2]) * flowad::kModelWidth /
                flowad::kSourceWidth);
  CheckNear(after[1] / after[2],
            (before[1] / before[2]) * flowad::kResizedHeight /
                    flowad::kSourceHeight -
                flowad::kCropY);
}

std::array<double, 2> Projected(const float* matrix,
                                const std::array<double, 4>& point) {
  std::array<double, 4> projected{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      projected[row] += matrix[row * 4 + col] * point[col];
    }
  }
  Check(projected[2] > 0, "test point is behind its camera");
  return {projected[0] / projected[2], projected[1] / projected[2]};
}

void TestEgoPose() {
  localization::Pose pose;
  pose.mutable_position()->set_x(437380);
  pose.mutable_position()->set_y(4432514);
  pose.mutable_position()->set_z(40);
  pose.set_heading(M_PI * 0.5);
  pose.mutable_linear_velocity()->set_y(2);
  pose.mutable_linear_acceleration_vrf()->set_x(0.2);
  pose.mutable_linear_acceleration_vrf()->set_y(1.0);
  pose.mutable_angular_velocity_vrf()->set_z(0.1);
  std::array<float, 18> condition;
  Check(FlowADTemporalState::BuildEgoPose(pose, &condition),
        "heading-only localization must supply ego_pose");
  CheckNear(condition[0], 437380);
  CheckNear(condition[1], 4432514);
  CheckNear(condition[2], 40);
  // Ego FLU heading north: wxyz=(sqrt(.5),0,0,sqrt(.5)).
  CheckNear(condition[3], std::sqrt(0.5));
  CheckNear(condition[4], 0);
  CheckNear(condition[5], 0);
  CheckNear(condition[6], std::sqrt(0.5));
  CheckNear(condition[7], 1);
  CheckNear(condition[8], -0.2);
  // Point3D's proto default is nan; an unset component must become zero, not
  // invalidate the frame.
  CheckNear(condition[9], 0);
  CheckNear(condition[10], 0);
  CheckNear(condition[11], 0);
  CheckNear(condition[12], 0.1);
  CheckNear(condition[13], 2);  // world north is ego forward
  CheckNear(condition[14], 0);
  CheckNear(condition[15], 0);
  CheckNear(condition[16], M_PI * 0.5);
  CheckNear(condition[17], 90);
  const auto heading_condition = condition;
  // Apollo's RFU->ENU quaternion is identity when ego faces north. This
  // MUST agree with heading fallback; copying raw IMU q or model-lidar q
  // would instead feed a different 90-degree orientation to the world model.
  pose.mutable_orientation()->set_qw(1);
  Check(FlowADTemporalState::BuildEgoPose(pose, &condition),
        "RFU quaternion localization rejected");
  for (size_t i = 0; i < condition.size(); ++i) {
    CheckNear(condition[i], heading_condition[i]);
  }
  // A present heading is authoritative even if an older localization message
  // also carries a partially populated quaternion.
  pose.mutable_orientation()->set_qz(std::sqrt(0.5));
  Check(FlowADTemporalState::BuildEgoPose(pose, &condition),
        "heading must win over partial quaternion");
  for (size_t i = 0; i < condition.size(); ++i) {
    CheckNear(condition[i], heading_condition[i]);
  }
  // With no heading, a partial RFU quaternion is completed and converted to
  // the same FLU convention used by T_global.
  pose.clear_heading();
  pose.clear_orientation();
  pose.mutable_orientation()->set_qz(std::sqrt(0.5));
  Check(FlowADTemporalState::BuildEgoPose(pose, &condition),
        "partial quaternion rejected");
  CheckNear(condition[3], 0);
  CheckNear(condition[6], 1);
  pose.clear_orientation();
  pose.set_heading(-M_PI * 0.5);
  Check(FlowADTemporalState::BuildEgoPose(pose, &condition), "negative yaw");
  CheckNear(condition[17], 270);
  pose.clear_linear_velocity();
  pose.clear_linear_acceleration_vrf();
  pose.clear_angular_velocity_vrf();
  Check(FlowADTemporalState::BuildEgoPose(pose, &condition), "missing can-bus");
  for (int i = 7; i < 16; ++i) CheckNear(condition[i], 0);
  pose.clear_orientation();
  pose.clear_heading();
  pose.mutable_orientation()->set_qw(0);
  Check(!FlowADTemporalState::BuildEgoPose(pose, &condition),
        "zero quaternion accepted");
  pose.clear_orientation();
  pose.mutable_position()->set_x(std::numeric_limits<double>::quiet_NaN());
  Check(!FlowADTemporalState::BuildEgoPose(pose, &condition),
        "nonfinite ego position accepted");
}

void TestCropProjection() {
  FlowADInput input;
  Check(input.Init(false), "input calibration init failed");
  const auto& matrices = input.lidar2img();
  // Raw published-image calibration, in e2e_config.pb.txt channel order:
  // slot 0 is CAM_FRONT, slot 3 is CAM_BACK. Model frame is x-right,
  // y-forward (see flowad_decoder.cc).
  const auto& raw = flowad::kLidar2Img;
  std::array<double, 16> front{}, back{};
  std::copy(raw.begin(), raw.begin() + 16, front.begin());
  std::copy(raw.begin() + 3 * 16, raw.begin() + 4 * 16, back.begin());
  for (double depth : {5.0, 10.0, 20.0, 40.0}) {
    for (double height : {-1.5, 0.0, 1.0}) {
      CheckPixelTransform(matrices.data(), front, {0, depth, height, 1});
      // The rear calibration is slot 3, matching e2e_config.pb.txt.
      CheckPixelTransform(matrices.data() + 3 * 16, back,
                          {0, -depth, height, 1});
    }
  }
  // Geometry contract: a point straight ahead of the car lands inside the
  // front camera crop, a point straight behind inside the rear crop, and
  // "right" in the model frame maps to the right of the front image and to
  // the left of the rear image. A FLU calibration (or a stale rig table)
  // fails these.
  const auto ahead = Projected(matrices.data(), {0, 10, -0.3, 1});
  Check(ahead[0] > 0 && ahead[0] < flowad::kModelWidth &&
            ahead[1] > 0 && ahead[1] < flowad::kModelHeight,
        "point ahead is outside the front crop");
  const auto behind = Projected(matrices.data() + 3 * 16, {0, -10, -0.3, 1});
  Check(behind[0] > 0 && behind[0] < flowad::kModelWidth &&
            behind[1] > 0 && behind[1] < flowad::kModelHeight,
        "point behind is outside the rear crop");
  const auto ahead_right = Projected(matrices.data(), {5, 10, -0.3, 1});
  Check(ahead_right[0] > ahead[0], "model +x must project right (front)");
  const auto behind_right = Projected(matrices.data() + 3 * 16,
                                      {5, -10, -0.3, 1});
  Check(behind_right[0] < behind[0], "model +x must project left (rear)");
}

}  // namespace
}  // namespace camera
}  // namespace perception
}  // namespace apollo

int main(int argc, char** argv) {
  apollo::cyber::Init(argv[0]);
  try {
    apollo::perception::camera::TestCropProjection();
    apollo::perception::camera::TestEgoPose();
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  std::cout << "PASS: FlowAD crop projection and ego_pose condition contracts\n";
  return 0;
}
