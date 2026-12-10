/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

// Sensor->world mapping contract: positions translate, vectors rotate.
#include "modules/e2e/util/e2e_object_transform.h"

#include <cmath>
#include <memory>
#include <vector>

#include "gtest/gtest.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

constexpr double kTolerance = 1e-6;

Eigen::Affine3d QuarterTurn() {
  return Eigen::Translation3d(10.0, 20.0, 0.0) *
         Eigen::AngleAxisd(M_PI * 0.5, Eigen::Vector3d::UnitZ());
}

base::ObjectPtr MakeObject() {
  base::ObjectPtr obj = std::make_shared<base::Object>();
  obj->camera_supplement.local_center = Eigen::Vector3f(3.0f, 0.0f, 0.0f);
  obj->center = obj->camera_supplement.local_center.cast<double>();
  obj->direction = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
  obj->theta = 0.0f;
  obj->velocity = Eigen::Vector3f(5.0f, 0.0f, 0.5f);
  obj->drops.fill(Eigen::Vector3d::Zero());
  obj->drops[0] = Eigen::Vector3d(1.0, 0.0, 0.0);
  obj->drops[1] = Eigen::Vector3d(0.0, 2.0, 0.0);
  return obj;
}

TEST(ObjectTransformTest, RotatesPositionHeadingAndVelocity) {
  std::vector<base::ObjectPtr> objects = {MakeObject()};
  TransformObjectsToWorld(QuarterTurn(), &objects, 60);
  ASSERT_EQ(objects.size(), 1u);
  const auto& obj = objects[0];

  // Position: rotate (3,0,0) by 90 degrees, then translate.
  EXPECT_NEAR(obj->center.x(), 10.0, kTolerance);
  EXPECT_NEAR(obj->center.y(), 23.0, kTolerance);
  EXPECT_NEAR(obj->center.z(), 0.0, kTolerance);
  // Heading follows the rotated direction.
  EXPECT_NEAR(obj->direction.x(), 0.0, kTolerance);
  EXPECT_NEAR(obj->direction.y(), 1.0, kTolerance);
  EXPECT_NEAR(obj->theta, M_PI * 0.5, kTolerance);
  // Velocity is a vector, so it rotates and must NOT be translated. z is
  // unchanged by a yaw-only transform.
  EXPECT_NEAR(obj->velocity.x(), 0.0, kTolerance);
  EXPECT_NEAR(obj->velocity.y(), 5.0, kTolerance);
  EXPECT_NEAR(obj->velocity.z(), 0.5, kTolerance);
  // Future positions get the full transform, translation included.
  EXPECT_NEAR(obj->drops[0].x(), 10.0, kTolerance);
  EXPECT_NEAR(obj->drops[0].y(), 21.0, kTolerance);
  EXPECT_NEAR(obj->drops[1].x(), 8.0, kTolerance);
  EXPECT_NEAR(obj->drops[1].y(), 20.0, kTolerance);
  // The raw sensor-frame measurement is not rewritten.
  EXPECT_NEAR(obj->camera_supplement.local_center[0], 3.0, kTolerance);
  EXPECT_NEAR(obj->camera_supplement.local_center[1], 0.0, kTolerance);
}

TEST(ObjectTransformTest, TransformsOnlyRequestedFuturePoints) {
  std::vector<base::ObjectPtr> objects = {MakeObject()};
  objects[0]->drops[2] = Eigen::Vector3d(4.0, 5.0, 6.0);
  TransformObjectsToWorld(QuarterTurn(), &objects, 2);
  EXPECT_NEAR(objects[0]->drops[1].x(), 8.0, kTolerance);
  // Points beyond the configured horizon stay untouched.
  EXPECT_NEAR(objects[0]->drops[2].x(), 4.0, kTolerance);
  EXPECT_NEAR(objects[0]->drops[2].y(), 5.0, kTolerance);
}

TEST(ObjectTransformTest, ClampsRequestToTheDropBuffer) {
  std::vector<base::ObjectPtr> objects = {MakeObject()};
  // 100 is the buffer size; a larger request must not write past it.
  TransformObjectsToWorld(QuarterTurn(), &objects, 1000);
  EXPECT_NEAR(objects[0]->drops[99].x(), 10.0, kTolerance);
  EXPECT_NEAR(objects[0]->drops[99].y(), 20.0, kTolerance);
}

TEST(ObjectTransformTest, HandlesNullInputs) {
  Eigen::Affine3d identity = Eigen::Affine3d::Identity();
  TransformObjectsToWorld(identity, nullptr, 60);
  std::vector<base::ObjectPtr> objects = {nullptr};
  TransformObjectsToWorld(identity, &objects, 60);
  SUCCEED();
}

}  // namespace
}  // namespace camera
}  // namespace perception
}  // namespace apollo

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
