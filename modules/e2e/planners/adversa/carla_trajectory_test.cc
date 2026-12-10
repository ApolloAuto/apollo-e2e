#include <cmath>
#include <limits>

#include "gtest/gtest.h"
#include "modules/e2e/planners/adversa/carla_trajectory.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

using common::Trajectory;
constexpr double kWheelbase = 2.6421;
constexpr double kMaxSteer = 7.401316 / 16.0;

void AddPose(double x, double y, Trajectory* poses) {
  auto* point = poses->add_trajectory_point();
  point->set_relative_time(0.5 * poses->trajectory_point_size());
  point->mutable_path_point()->set_x(x);
  point->mutable_path_point()->set_y(y);
  // The released closed-loop controller uses only XY from the pose head.
  point->mutable_path_point()->set_theta(1.3);
}

TEST(AdversaCarlaTrajectory, UsesEntireStandstillPrediction) {
  // Recorded Null prediction at rest. Expected states come from the release's
  // reference_states + ILQRSolver at the same wheelbase and wheel limit.
  const double xy[][2] = {
      {-1.064014554, .2480672002}, {-1.251916051, .185772717},
      {-.2361739874, .06254184246}, {1.114385605, .1322200894},
      {2.682055235, .05254077911}, {5.350552559, .05130660534},
      {7.781085491, -.1673098803}, {9.889348984, -.1845958233},
  };
  Trajectory path;
  for (const auto& p : xy) AddPose(p[0], p[1], &path);
  ASSERT_TRUE(BuildAdversaCarlaTrajectory(path, 0, 0, kWheelbase, kMaxSteer, &path));
  ASSERT_EQ(path.trajectory_point_size(), 17);
  const auto& start = path.trajectory_point(0);
  EXPECT_EQ(start.path_point().x(), 0);
  EXPECT_EQ(start.path_point().y(), 0);
  EXPECT_EQ(start.path_point().theta(), 0);
  EXPECT_EQ(start.v(), 0);
  EXPECT_NEAR(start.a(), .59086784, 1e-4);
  for (int i = 0; i < path.trajectory_point_size(); ++i) {
    EXPECT_DOUBLE_EQ(path.trajectory_point(i).relative_time(), .25 * i);
    EXPECT_GE(path.trajectory_point(i).v(), 0);
  }
  const auto& end = path.trajectory_point(16);
  EXPECT_NEAR(end.path_point().x(), 8.75347716, 1e-4);
  EXPECT_NEAR(end.path_point().y(), -.15927574, 1e-4);
  EXPECT_NEAR(end.path_point().theta(), -.04067906, 1e-4);
  EXPECT_NEAR(end.v(), 3.78263786, 1e-4);
}

TEST(AdversaCarlaTrajectory, TracksBothTurnDirectionsFromMeasuredSteering) {
  for (int sign : {-1, 1}) {
    Trajectory path, output;
    for (int i = 1; i <= 8; ++i) {
      const double t = .5 * i;
      AddPose(3 * t, sign * .28 * t * t, &path);
    }
    const double wheel = sign * .08;
    ASSERT_TRUE(BuildAdversaCarlaTrajectory(path, 3, wheel, kWheelbase, kMaxSteer, &output));
    const auto& start = output.trajectory_point(0);
    EXPECT_DOUBLE_EQ(start.v(), 3);
    EXPECT_DOUBLE_EQ(start.steer(), wheel);
    EXPECT_NEAR(start.path_point().kappa(), std::tan(wheel) / kWheelbase, 1e-9);
    const auto& end = output.trajectory_point(16);
    EXPECT_NEAR(end.path_point().x(), 11.90418203, 1e-4);
    EXPECT_NEAR(end.path_point().y(), sign * 4.25680653, 1e-4);
    EXPECT_NEAR(end.path_point().theta(), sign * .67216316, 1e-4);
  }
}

TEST(AdversaCarlaTrajectory, HoldsInDriveAndRejectsInvalidInputs) {
  for (int sign : {0, -1}) {
    Trajectory path, output;
    for (int i = 1; i <= 8; ++i) AddPose(sign * .5 * i, 0, &path);
    ASSERT_TRUE(BuildAdversaCarlaTrajectory(path, 0, 0, kWheelbase, kMaxSteer, &output));
    for (const auto& p : output.trajectory_point()) {
      EXPECT_DOUBLE_EQ(p.v(), 0);
      EXPECT_DOUBLE_EQ(p.path_point().x(), 0);
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(BuildAdversaCarlaTrajectory(path, nan, 0, kWheelbase, kMaxSteer, &output));
    path.mutable_trajectory_point(3)->set_relative_time(1.5);
    EXPECT_FALSE(BuildAdversaCarlaTrajectory(path, 0, 0, kWheelbase, kMaxSteer, &output));
  }
}

}  // namespace
}  // namespace camera
}  // namespace perception
}  // namespace apollo
