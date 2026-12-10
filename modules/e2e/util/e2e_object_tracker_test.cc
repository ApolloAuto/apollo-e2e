/******************************************************************************
 * Copyright 2024 The Apollo Authors. All Rights Reserved.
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

#include "modules/e2e/util/e2e_object_tracker.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "cyber/cyber.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

using base::ObjectPtr;
using base::ObjectType;

constexpr double kDt = 0.1;

ObjectPtr MakeObj(ObjectType type, double x, double y) {
  ObjectPtr obj = std::make_shared<base::Object>();
  obj->type = type;
  obj->center = Eigen::Vector3d(x, y, 0.5);
  obj->size = Eigen::Vector3f(4.0f, 2.0f, 1.5f);
  obj->theta = 0.3f;
  obj->confidence = 0.42f;
  obj->velocity = Eigen::Vector3f(7.0f, 7.0f, 0.25f);  // "model" velocity
  for (size_t i = 0; i < obj->drops.size(); ++i) {
    obj->drops[i] = Eigen::Vector3d(x + 0.1 * i, y, 0.0);
  }
  obj->drop_num = 6;
  return obj;
}

std::vector<int> Ids(const std::vector<ObjectPtr> &objs) {
  std::vector<int> ids;
  for (const auto &o : objs) {
    ids.push_back(o ? o->track_id : -2);
  }
  return ids;
}

TEST(E2EObjectTrackerTest, StableIdsForStaticObjects) {
  E2EObjectTracker tracker;
  std::vector<int> first_ids;
  for (int f = 0; f < 5; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10, 0),
                                   MakeObj(ObjectType::PEDESTRIAN, 5, 3)};
    ASSERT_TRUE(tracker.Update(100.0 + f * kDt, &objs));
    if (f == 0) {
      first_ids = Ids(objs);
      EXPECT_NE(first_ids[0], first_ids[1]);
    } else {
      EXPECT_EQ(Ids(objs), first_ids);
    }
    EXPECT_DOUBLE_EQ(objs[0]->latest_tracked_time, 100.0 + f * kDt);
    EXPECT_NEAR(objs[0]->tracking_time, f * kDt, 1e-9);
  }
  EXPECT_EQ(tracker.num_tracks(), 2u);
}

TEST(E2EObjectTrackerTest, BlockingPedestrianReassociatesAfterLongDropout) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> measurements = {
      MakeObj(ObjectType::PEDESTRIAN, 5.0, 0.0)};
  ASSERT_TRUE(tracker.Update(1.0, &measurements));
  const auto blocker = MakeObj(ObjectType::PEDESTRIAN, 5.0, 0.0);
  measurements = {blocker, MakeObj(ObjectType::PEDESTRIAN, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(1.1, &measurements));
  ASSERT_EQ(tracker.num_tracks(), 2u);

  ASSERT_TRUE(tracker.Update(8.0, nullptr, blocker.get()));
  EXPECT_EQ(tracker.num_tracks(), 1u);
  std::vector<ObjectPtr> coasted;
  EXPECT_EQ(tracker.AppendCoasted(8.0, &coasted), 0);
  EXPECT_EQ(tracker.AppendCoasted(8.0, &coasted, /*for_bypass=*/true), 0);

  measurements = {MakeObj(ObjectType::PEDESTRIAN, 5.0, 1.9)};
  ASSERT_TRUE(tracker.Update(8.1, &measurements, blocker.get()));
  EXPECT_EQ(measurements.front()->track_id, blocker->track_id);
  EXPECT_DOUBLE_EQ(measurements.front()->latest_tracked_time, 8.1);
  ASSERT_TRUE(tracker.Update(18.2, nullptr, blocker.get()));
  EXPECT_EQ(tracker.num_tracks(), 0u);
}

TEST(E2EObjectTrackerTest, BlockingPedestrianKeepsIdAcrossConeLabel) {
  E2EObjectTracker tracker;
  const auto blocker = MakeObj(ObjectType::PEDESTRIAN, 5.0, 0.0);
  std::vector<ObjectPtr> measurements{blocker};
  ASSERT_TRUE(tracker.Update(1.0, &measurements));

  const auto cone = MakeObj(ObjectType::UNKNOWN_UNMOVABLE, 5.2, 0.1);
  cone->sub_type = base::ObjectSubType::TRAFFICCONE;
  cone->size = Eigen::Vector3f(0.55f, 0.55f, 1.25f);
  const auto short_cone = std::make_shared<base::Object>(*cone);
  short_cone->center.y() = -0.5;
  short_cone->size.z() = 0.7f;
  measurements = {cone, short_cone};
  ASSERT_TRUE(tracker.Update(1.1, &measurements, blocker.get()));
  EXPECT_EQ(cone->track_id, blocker->track_id);
  EXPECT_NE(short_cone->track_id, blocker->track_id);
  EXPECT_EQ(cone->sub_type, base::ObjectSubType::TRAFFICCONE);

  measurements = {MakeObj(ObjectType::PEDESTRIAN, 5.2, 0.4)};
  ASSERT_TRUE(tracker.Update(4.0, &measurements, blocker.get()));
  EXPECT_EQ(measurements.front()->track_id, blocker->track_id);
}

TEST(E2EObjectTrackerTest, WeakBlockingPedestrianDoesNotMoveTrackState) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> measurements{
      MakeObj(ObjectType::PEDESTRIAN, 5.0, 0.0)};
  ASSERT_TRUE(tracker.Update(1.0, &measurements));
  const auto blocker = MakeObj(ObjectType::PEDESTRIAN, 5.0, 0.0);
  measurements = {blocker};
  ASSERT_TRUE(tracker.Update(1.1, &measurements));

  const auto weak = MakeObj(ObjectType::PEDESTRIAN, 5.9, 0.0);
  weak->confidence = 0.18f;
  measurements = {weak};
  ASSERT_TRUE(tracker.Update(1.2, &measurements, blocker.get(), 0.22));
  EXPECT_EQ(weak->track_id, blocker->track_id);
  EXPECT_DOUBLE_EQ(weak->center.x(), 5.9);

  std::vector<ObjectPtr> coasted;
  ASSERT_EQ(tracker.AppendCoasted(1.2, &coasted), 1);
  EXPECT_EQ(coasted.front()->center, blocker->center);
  EXPECT_DOUBLE_EQ(coasted.front()->latest_tracked_time, 1.1);
}

TEST(E2EObjectTrackerTest, GeometryAndConfidenceUntouched) {
  E2EObjectTracker tracker;
  for (int f = 0; f < 8; ++f) {
    const double x = 10.0 + 1.0 * f * kDt;
    ObjectPtr obj = MakeObj(ObjectType::VEHICLE, x, 2.0);
    const base::Object before = *obj;
    std::vector<ObjectPtr> objs = {obj};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    ASSERT_EQ(objs.size(), 1u);
    EXPECT_EQ(obj->center, before.center);
    EXPECT_EQ(obj->size, before.size);
    EXPECT_EQ(obj->theta, before.theta);
    EXPECT_EQ(obj->direction, before.direction);
    EXPECT_EQ(obj->type, before.type);
    EXPECT_EQ(obj->sub_type, before.sub_type);
    EXPECT_EQ(obj->confidence, before.confidence);
    EXPECT_EQ(obj->type_probs, before.type_probs);
    EXPECT_EQ(obj->velocity_confidence, before.velocity_confidence);
    EXPECT_EQ(obj->velocity_converged, before.velocity_converged);
    EXPECT_EQ(obj->drop_num, before.drop_num);
    for (size_t i = 0; i < obj->drops.size(); ++i) {
      EXPECT_EQ(obj->drops[i], before.drops[i]);
    }
    // Vertical velocity is never written.
    EXPECT_EQ(obj->velocity.z(), before.velocity.z());
  }
}

// Same scene, different input order per frame: identical ID per object.
TEST(E2EObjectTrackerTest, DeterministicUnderReorderedInputs) {
  E2EObjectTracker a;
  E2EObjectTracker b;
  for (int f = 0; f < 12; ++f) {
    const double t = f * kDt;
    // Two close pedestrians, a car, a cyclist, and an object entering late.
    std::vector<ObjectPtr> src = {
        MakeObj(ObjectType::PEDESTRIAN, 3.0 + 0.1 * f, 1.0),
        MakeObj(ObjectType::PEDESTRIAN, 3.5 + 0.1 * f, 1.0),
        MakeObj(ObjectType::VEHICLE, 20.0 - 0.8 * f, -2.0),
        MakeObj(ObjectType::BICYCLE, 8.0, 4.0 + 0.3 * f),
    };
    if (f >= 4) {
      src.push_back(MakeObj(ObjectType::VEHICLE, 30.0, 6.0));
      src.push_back(MakeObj(ObjectType::PEDESTRIAN, -5.0, -5.0));
    }
    std::vector<ObjectPtr> in_a;
    std::vector<ObjectPtr> in_b;
    for (const auto &o : src) {
      in_a.push_back(std::make_shared<base::Object>(*o));
      in_b.push_back(std::make_shared<base::Object>(*o));
    }
    // b sees a reversed then rotated order.
    std::vector<int> perm(src.size());
    for (size_t i = 0; i < perm.size(); ++i) {
      perm[i] = static_cast<int>(i);
    }
    std::reverse(perm.begin(), perm.end());
    std::rotate(perm.begin(), perm.begin() + (f % perm.size()), perm.end());
    std::vector<ObjectPtr> permuted;
    for (int idx : perm) {
      permuted.push_back(in_b[idx]);
    }
    ASSERT_TRUE(a.Update(t, &in_a));
    ASSERT_TRUE(b.Update(t, &permuted));
    for (size_t i = 0; i < src.size(); ++i) {
      EXPECT_EQ(in_a[i]->track_id, in_b[i]->track_id)
          << "frame " << f << " object " << i;
      EXPECT_EQ(in_a[i]->velocity, in_b[i]->velocity);
    }
  }
}

// Two vehicles pass each other with a small lateral offset; the constant
// velocity prediction keeps their IDs from swapping after the crossing.
TEST(E2EObjectTrackerTest, CrossingTargetsKeepIds) {
  E2EObjectTracker tracker;
  int id_a = -1;
  int id_b = -1;
  for (int f = 0; f <= 8; ++f) {
    const double ax = 0.0 + 5.0 * f * kDt;
    const double bx = 4.0 - 5.0 * f * kDt;
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, ax, 0.0),
                                   MakeObj(ObjectType::VEHICLE, bx, 0.4)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    if (f == 0) {
      id_a = objs[0]->track_id;
      id_b = objs[1]->track_id;
      ASSERT_NE(id_a, id_b);
    }
    EXPECT_EQ(objs[0]->track_id, id_a) << "frame " << f;
    EXPECT_EQ(objs[1]->track_id, id_b) << "frame " << f;
  }
}

TEST(E2EObjectTrackerTest, TypeGateBlocksIncompatibleClasses) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::PEDESTRIAN, 0.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  const int ped_id = f0[0]->track_id;

  // A vehicle at the pedestrian's spot while the pedestrian is occluded.
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 0.1, 0.0)};
  ASSERT_TRUE(tracker.Update(kDt, &f1));
  EXPECT_NE(f1[0]->track_id, ped_id);

  // The pedestrian reappears and recovers its own ID.
  std::vector<ObjectPtr> f2 = {MakeObj(ObjectType::VEHICLE, 0.2, 0.0),
                               MakeObj(ObjectType::PEDESTRIAN, 0.0, 0.1)};
  ASSERT_TRUE(tracker.Update(2 * kDt, &f2));
  EXPECT_EQ(f2[0]->track_id, f1[0]->track_id);
  EXPECT_EQ(f2[1]->track_id, ped_id);
}

TEST(E2EObjectTrackerTest, UnknownAndUnknownMovableAreCompatible) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::UNKNOWN, 1.0, 1.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::UNKNOWN_MOVABLE, 1.1, 1.0)};
  ASSERT_TRUE(tracker.Update(kDt, &f1));
  EXPECT_EQ(f1[0]->track_id, f0[0]->track_id);
  std::vector<ObjectPtr> f2 = {
      MakeObj(ObjectType::UNKNOWN_UNMOVABLE, 1.1, 1.0)};
  ASSERT_TRUE(tracker.Update(2 * kDt, &f2));
  EXPECT_NE(f2[0]->track_id, f0[0]->track_id);
}

TEST(E2EObjectTrackerTest, DistanceGateCreatesNewTrack) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::PEDESTRIAN, 0.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  // Pedestrian gate is 1.0 m + 2.5 m/s * 0.1 s = 1.25 m.
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::PEDESTRIAN, 1.5, 0.0)};
  ASSERT_TRUE(tracker.Update(kDt, &f1));
  EXPECT_NE(f1[0]->track_id, f0[0]->track_id);
}

TEST(E2EObjectTrackerTest, ShortOcclusionKeepsIdAndNoGhosts) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0),
                               MakeObj(ObjectType::VEHICLE, -10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  const int occluded_id = f0[0]->track_id;
  // Occluded for frames at 0.1 .. 0.4 s: only the other car is output.
  for (int f = 1; f <= 4; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, -10.0, 0.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    ASSERT_EQ(objs.size(), 1u);
    EXPECT_EQ(objs[0]->track_id, f0[1]->track_id);
    EXPECT_EQ(tracker.last_stats().coasting, 1);
  }
  // Back after 0.5 s: within the 0.8 s TTL.
  std::vector<ObjectPtr> f5 = {MakeObj(ObjectType::VEHICLE, 10.2, 0.0)};
  ASSERT_TRUE(tracker.Update(5 * kDt, &f5));
  EXPECT_EQ(f5[0]->track_id, occluded_id);

  // An empty frame never emits anything.
  std::vector<ObjectPtr> none;
  ASSERT_TRUE(tracker.Update(6 * kDt, &none));
  EXPECT_TRUE(none.empty());
}

TEST(E2EObjectTrackerTest, CoastedTracksFillShortGaps) {
  E2EObjectTrackerOptions opts;
  opts.max_coast_s = 0.25;
  E2EObjectTracker tracker(opts);
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  const int id = f0[0]->track_id;
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 10.2, 0.0)};
  ASSERT_TRUE(tracker.Update(kDt, &f1));
  ASSERT_EQ(f1[0]->track_id, id);

  // One missed frame: a coasted object keeps the last geometry at the last
  // observed center (velocity is not confirmed after two samples).
  std::vector<ObjectPtr> empty;
  ASSERT_TRUE(tracker.Update(2 * kDt, &empty));
  std::vector<ObjectPtr> out;
  EXPECT_EQ(tracker.AppendCoasted(2 * kDt, &out), 1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0]->track_id, id);
  EXPECT_DOUBLE_EQ(out[0]->latest_tracked_time, kDt);
  EXPECT_NEAR(out[0]->tracking_time, 2 * kDt, 1e-9);
  EXPECT_FLOAT_EQ(out[0]->center.x(), 10.2f);
  EXPECT_EQ(out[0]->size, f1[0]->size);
  EXPECT_EQ(out[0]->type, f1[0]->type);
  EXPECT_EQ(out[0]->sub_type, f1[0]->sub_type);
  EXPECT_EQ(out[0]->drop_num, f1[0]->drop_num);
  EXPECT_EQ(tracker.last_stats().emitted_coasted, 1);

  // A matched frame emits nothing.
  std::vector<ObjectPtr> f3 = {MakeObj(ObjectType::VEHICLE, 10.4, 0.0)};
  ASSERT_TRUE(tracker.Update(3 * kDt, &f3));
  ASSERT_EQ(f3[0]->track_id, id);
  out.clear();
  EXPECT_EQ(tracker.AppendCoasted(3 * kDt, &out), 0);

  // Beyond max_coast_s: no output, but the track is still alive for the TTL.
  std::vector<ObjectPtr> empty2;
  ASSERT_TRUE(tracker.Update(0.6, &empty2));
  out.clear();
  EXPECT_EQ(tracker.AppendCoasted(0.6, &out), 0);
  EXPECT_EQ(tracker.num_tracks(), 1u);
}

TEST(E2EObjectTrackerTest, OneOffDetectionIsNotCoasted) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::PEDESTRIAN, 3.0, 1.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  std::vector<ObjectPtr> empty;
  ASSERT_TRUE(tracker.Update(kDt, &empty));
  std::vector<ObjectPtr> out;
  EXPECT_EQ(tracker.AppendCoasted(kDt, &out), 0);
  EXPECT_TRUE(out.empty());
}

TEST(E2EObjectTrackerTest, BypassOccupancySurvivesPublicationGap) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> detected = {MakeObj(ObjectType::VEHICLE, 24.0, 3.5)};
  ASSERT_TRUE(tracker.Update(0.0, &detected));
  std::vector<ObjectPtr> out;
  ASSERT_TRUE(tracker.Update(0.55, &out));
  EXPECT_EQ(tracker.AppendCoasted(0.55, &out), 0);
  ASSERT_EQ(tracker.AppendCoasted(0.55, &out, /*for_bypass=*/true), 1);
  EXPECT_EQ(out.front()->track_id, detected.front()->track_id);
  EXPECT_DOUBLE_EQ(out.front()->latest_tracked_time, 0.0);
  EXPECT_EQ(tracker.last_stats().emitted_coasted, 0);

  out.clear();
  ASSERT_TRUE(tracker.Update(0.81, &out));
  EXPECT_EQ(tracker.AppendCoasted(0.81, &out, /*for_bypass=*/true), 0);
}

TEST(E2EObjectTrackerTest, RetainsBlockerIdWithoutExtendingCoasting) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> objects = {MakeObj(ObjectType::VEHICLE, 8.0, 0.0),
                                   MakeObj(ObjectType::VEHICLE, 20.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &objects));
  const auto blocker = objects.front();
  const int other_id = objects.back()->track_id;

  objects.clear();
  ASSERT_TRUE(tracker.Update(1.0, &objects, blocker.get()));
  EXPECT_EQ(tracker.num_tracks(), 1u);
  EXPECT_EQ(tracker.AppendCoasted(1.0, &objects, /*for_bypass=*/true), 0);

  objects = {MakeObj(ObjectType::VEHICLE, 8.5, 0.5),
             MakeObj(ObjectType::VEHICLE, 20.0, 0.0)};
  ASSERT_TRUE(tracker.Update(1.2, &objects, blocker.get()));
  EXPECT_EQ(objects.front()->track_id, blocker->track_id);
  EXPECT_NE(objects.back()->track_id, other_id);

  objects.clear();
  ASSERT_TRUE(tracker.Update(3.71, &objects, blocker.get()));
  EXPECT_EQ(tracker.num_tracks(), 0u);
}

TEST(E2EObjectTrackerTest, CoastingCanBeDisabled) {
  E2EObjectTrackerOptions opts;
  opts.emit_coasted = false;
  E2EObjectTracker tracker(opts);
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 10.1, 0.0)};
  ASSERT_TRUE(tracker.Update(kDt, &f1));
  std::vector<ObjectPtr> empty;
  ASSERT_TRUE(tracker.Update(2 * kDt, &empty));
  std::vector<ObjectPtr> out;
  EXPECT_EQ(tracker.AppendCoasted(2 * kDt, &out), 0);
}

TEST(E2EObjectTrackerTest, ConfirmedVelocityPredictsCoastedCenter) {
  E2EObjectTracker tracker;
  double x = 10.0;
  for (int f = 0; f < 6; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, x, 0.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    x += 0.2;  // 2 m/s
  }
  std::vector<ObjectPtr> empty;
  ASSERT_TRUE(tracker.Update(0.6, &empty));
  std::vector<ObjectPtr> out;
  ASSERT_EQ(tracker.AppendCoasted(0.6, &out), 1);
  EXPECT_NEAR(out[0]->center.x(), 11.2, 1e-3);
}

TEST(E2EObjectTrackerTest, TrackExpiresAfterTtl) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  std::vector<ObjectPtr> empty;
  ASSERT_TRUE(tracker.Update(0.3, &empty));
  EXPECT_EQ(tracker.num_tracks(), 1u);
  ASSERT_TRUE(tracker.Update(0.7, &empty));
  EXPECT_EQ(tracker.num_tracks(), 1u);
  ASSERT_TRUE(tracker.Update(0.91, &empty));
  EXPECT_EQ(tracker.num_tracks(), 0u);
  EXPECT_EQ(tracker.last_stats().expired, 1);
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(1.0, &f1));
  EXPECT_NE(f1[0]->track_id, f0[0]->track_id);
  EXPECT_GT(f1[0]->track_id, f0[0]->track_id);
}

TEST(E2EObjectTrackerTest, LongGapWithoutFramesExpires) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(5.0, &f1));  // dropped frames / message gap
  EXPECT_NE(f1[0]->track_id, f0[0]->track_id);
  EXPECT_EQ(tracker.num_tracks(), 1u);
}

TEST(E2EObjectTrackerTest, ReplayBackwardsResetsWithIncreasingIds) {
  E2EObjectTracker tracker;
  int max_id = -1;
  for (int f = 0; f < 3; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10, 0),
                                   MakeObj(ObjectType::PEDESTRIAN, 3, 3)};
    ASSERT_TRUE(tracker.Update(50.0 + f * kDt, &objs));
    EXPECT_FALSE(tracker.last_stats().reset);
    for (int id : Ids(objs)) {
      max_id = std::max(max_id, id);
    }
  }
  // Replay rewinds to an earlier time: tracks are discarded.
  std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10, 0),
                                 MakeObj(ObjectType::PEDESTRIAN, 3, 3)};
  ASSERT_TRUE(tracker.Update(40.0, &objs));
  EXPECT_TRUE(tracker.last_stats().reset);
  EXPECT_EQ(tracker.reset_count(), 1);
  EXPECT_EQ(tracker.num_tracks(), 2u);
  EXPECT_DOUBLE_EQ(tracker.last_timestamp(), 40.0);
  for (int id : Ids(objs)) {
    EXPECT_GT(id, max_id);
  }
  EXPECT_DOUBLE_EQ(objs[0]->tracking_time, 0.0);
  // Model velocity again passes through after the reset.
  EXPECT_FLOAT_EQ(objs[0]->velocity.x(), 7.0f);

  // Tracking continues normally from the new time base.
  std::vector<ObjectPtr> next = {MakeObj(ObjectType::VEHICLE, 10, 0)};
  ASSERT_TRUE(tracker.Update(40.0 + kDt, &next));
  EXPECT_FALSE(tracker.last_stats().reset);
  EXPECT_EQ(next[0]->track_id, objs[0]->track_id);
}

TEST(E2EObjectTrackerTest, ExplicitResetKeepsIdsMonotonic) {
  E2EObjectTracker tracker(E2EObjectTrackerOptions(), 100);
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 0, 0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  EXPECT_EQ(f0[0]->track_id, 100);
  tracker.Reset();
  EXPECT_EQ(tracker.num_tracks(), 0u);
  EXPECT_FALSE(tracker.has_last_timestamp());
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 0, 0)};
  ASSERT_TRUE(tracker.Update(0.0, &f1));
  EXPECT_EQ(f1[0]->track_id, 101);
}

TEST(E2EObjectTrackerTest, DuplicateTimestampKeepsIdsWithoutVelocitySamples) {
  E2EObjectTracker tracker;
  int id = -1;
  for (int i = 0; i < 6; ++i) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
    ASSERT_TRUE(tracker.Update(1.0, &objs));
    if (i == 0) {
      id = objs[0]->track_id;
    } else {
      EXPECT_TRUE(tracker.last_stats().duplicate_timestamp);
      EXPECT_FALSE(tracker.last_stats().reset);
    }
    EXPECT_EQ(objs[0]->track_id, id);
    EXPECT_DOUBLE_EQ(objs[0]->tracking_time, 0.0);
    // Never confirmed from repeated same-time frames.
    EXPECT_FLOAT_EQ(objs[0]->velocity.x(), 7.0f);
    EXPECT_FLOAT_EQ(objs[0]->velocity.y(), 7.0f);
  }
  EXPECT_EQ(tracker.num_tracks(), 1u);
}

TEST(E2EObjectTrackerTest, ModelVelocityPreservedUntilConfirmed) {
  E2EObjectTracker tracker;
  for (int f = 0; f < 8; ++f) {
    std::vector<ObjectPtr> objs = {
        MakeObj(ObjectType::VEHICLE, 10.0 + 2.0 * f * kDt, 1.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    const auto &v = objs[0]->velocity;
    // Default confirmation: 3 hits and 3 finite-difference samples, which
    // first happens on the fourth frame (f == 3).
    if (f < 3) {
      EXPECT_FLOAT_EQ(v.x(), 7.0f) << "frame " << f;
      EXPECT_FLOAT_EQ(v.y(), 7.0f) << "frame " << f;
      EXPECT_EQ(tracker.last_stats().velocity_overrides, 0);
    } else {
      EXPECT_NEAR(v.x(), 2.0, 1e-4) << "frame " << f;
      EXPECT_NEAR(v.y(), 0.0, 1e-4) << "frame " << f;
      EXPECT_EQ(tracker.last_stats().velocity_overrides, 1);
    }
    EXPECT_FLOAT_EQ(v.z(), 0.25f);
  }
}

TEST(E2EObjectTrackerTest, SeparatesBoxJitterFromSustainedMotion) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> objects;
  for (int frame = 0; frame < 20; ++frame) {
    const double dx = frame % 2 == 0 ? -0.35 : 0.35;
    objects = {MakeObj(ObjectType::VEHICLE, 10.0 + dx, 1.0)};
    ASSERT_TRUE(tracker.Update(frame * kDt, &objects));
  }
  const int track_id = objects.front()->track_id;
  EXPECT_EQ(objects.front()->motion_state, base::MotionState::STATIONARY);
  EXPECT_FLOAT_EQ(objects.front()->velocity.x(), 7.0f);

  for (int frame = 20; frame < 33; ++frame) {
    objects = {MakeObj(ObjectType::VEHICLE, 10.35 + (frame - 19) * 0.2, 1.0)};
    ASSERT_TRUE(tracker.Update(frame * kDt, &objects));
  }
  EXPECT_EQ(objects.front()->track_id, track_id);
  EXPECT_EQ(objects.front()->motion_state, base::MotionState::MOVING);
}

TEST(E2EObjectTrackerTest, VelocityOverrideCanBeDisabled) {
  E2EObjectTrackerOptions opts;
  opts.override_velocity_when_confirmed = false;
  E2EObjectTracker tracker(opts);
  for (int f = 0; f < 8; ++f) {
    std::vector<ObjectPtr> objs = {
        MakeObj(ObjectType::VEHICLE, 10.0 + 2.0 * f * kDt, 1.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    EXPECT_FLOAT_EQ(objs[0]->velocity.x(), 7.0f);
  }
}

TEST(E2EObjectTrackerTest, HighRateFramesSampleVelocityOverMinDt) {
  E2EObjectTracker tracker;
  int id = -1;
  // 10 ms frame spacing is below min_velocity_dt_s (30 ms), so velocity is
  // sampled against an older reference point instead of frame to frame.
  for (int f = 0; f < 30; ++f) {
    std::vector<ObjectPtr> objs = {
        MakeObj(ObjectType::VEHICLE, 10.0 + 0.02 * f, 1.0)};
    ASSERT_TRUE(tracker.Update(f * 0.01, &objs));
    if (f == 0) {
      id = objs[0]->track_id;
    }
    EXPECT_EQ(objs[0]->track_id, id);
    if (f <= 2) {
      // Less than 30 ms of history: no sample yet, model velocity kept.
      EXPECT_FLOAT_EQ(objs[0]->velocity.x(), 7.0f) << "frame " << f;
    }
    if (f == 29) {
      EXPECT_NEAR(objs[0]->velocity.x(), 2.0, 1e-3);
      EXPECT_NEAR(objs[0]->velocity.y(), 0.0, 1e-3);
    }
  }
}

TEST(E2EObjectTrackerTest, IntervalAboveMaxDtGivesNoSample) {
  E2EObjectTrackerOptions opts;
  opts.ttl_s = 2.0;
  opts.max_velocity_dt_s = 0.3;
  E2EObjectTracker tracker(opts);
  // Every frame is 0.5 s apart: matched, but never a velocity sample.
  for (int f = 0; f < 8; ++f) {
    std::vector<ObjectPtr> objs = {
        MakeObj(ObjectType::VEHICLE, 10.0 + 0.5 * f, 1.0)};
    ASSERT_TRUE(tracker.Update(f * 0.5, &objs));
    EXPECT_EQ(tracker.last_stats().births, f == 0 ? 1 : 0);
    EXPECT_FLOAT_EQ(objs[0]->velocity.x(), 7.0f) << "frame " << f;
  }
}

TEST(E2EObjectTrackerTest, VelocityJumpDeconfirms) {
  E2EObjectTracker tracker;
  double x = 10.0;
  for (int f = 0; f < 5; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, x, 0.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    x += 0.2;  // 2 m/s
  }
  // A 1.2 m lateral jump in 0.1 s (12 m/s sideways) stays inside the vehicle
  // gate but is an implausible velocity change.
  std::vector<ObjectPtr> jump = {MakeObj(ObjectType::VEHICLE, x, 1.2)};
  ASSERT_TRUE(tracker.Update(5 * kDt, &jump));
  EXPECT_EQ(tracker.last_stats().matched, 1);
  EXPECT_FLOAT_EQ(jump[0]->velocity.x(), 7.0f);
  EXPECT_FLOAT_EQ(jump[0]->velocity.y(), 7.0f);
}

TEST(E2EObjectTrackerTest, NonFiniteCenterIsNotTracked) {
  E2EObjectTracker tracker;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  int prev_bad_id = -1;
  int good_id = -1;
  for (int f = 0; f < 4; ++f) {
    ObjectPtr bad = MakeObj(ObjectType::VEHICLE, nan, 0.0);
    ObjectPtr inf = MakeObj(ObjectType::VEHICLE, 0.0,
                            std::numeric_limits<double>::infinity());
    ObjectPtr good = MakeObj(ObjectType::VEHICLE, 5.0, 0.0);
    std::vector<ObjectPtr> objs = {bad, good, inf};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    ASSERT_EQ(objs.size(), 3u);
    EXPECT_EQ(tracker.last_stats().untracked, 2);
    EXPECT_GE(bad->track_id, 0);
    EXPECT_NE(bad->track_id, inf->track_id);
    EXPECT_NE(bad->track_id, good->track_id);
    EXPECT_NE(bad->track_id, prev_bad_id);
    EXPECT_FLOAT_EQ(bad->velocity.x(), 7.0f);
    EXPECT_TRUE(std::isnan(bad->center.x()));
    if (f == 0) {
      good_id = good->track_id;
    }
    EXPECT_EQ(good->track_id, good_id);
    prev_bad_id = bad->track_id;
  }
  EXPECT_EQ(tracker.num_tracks(), 1u);
}

TEST(E2EObjectTrackerTest, NonFiniteTimestampResets) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 5.0, 0.0)};
  ASSERT_TRUE(tracker.Update(1.0, &f0));
  std::vector<ObjectPtr> f1 = {MakeObj(ObjectType::VEHICLE, 5.0, 0.0)};
  EXPECT_FALSE(
      tracker.Update(std::numeric_limits<double>::quiet_NaN(), &f1));
  EXPECT_FALSE(tracker.last_stats().timestamp_valid);
  EXPECT_EQ(tracker.num_tracks(), 0u);
  EXPECT_GT(f1[0]->track_id, f0[0]->track_id);
  EXPECT_TRUE(std::isfinite(f1[0]->latest_tracked_time));
  EXPECT_FLOAT_EQ(f1[0]->velocity.x(), 7.0f);

  std::vector<ObjectPtr> f2 = {MakeObj(ObjectType::VEHICLE, 5.0, 0.0)};
  EXPECT_FALSE(
      tracker.Update(std::numeric_limits<double>::infinity(), &f2));
  EXPECT_GT(f2[0]->track_id, f1[0]->track_id);

  // Recovers on the next finite timestamp, even an earlier one.
  std::vector<ObjectPtr> f3 = {MakeObj(ObjectType::VEHICLE, 5.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.5, &f3));
  EXPECT_EQ(tracker.num_tracks(), 1u);
  std::vector<ObjectPtr> f4 = {MakeObj(ObjectType::VEHICLE, 5.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.6, &f4));
  EXPECT_EQ(f4[0]->track_id, f3[0]->track_id);
}

TEST(E2EObjectTrackerTest, NullInputsAreSafe) {
  E2EObjectTracker tracker;
  EXPECT_TRUE(tracker.Update(0.0, nullptr));
  std::vector<ObjectPtr> objs = {nullptr, MakeObj(ObjectType::VEHICLE, 1, 1),
                                 nullptr};
  ASSERT_TRUE(tracker.Update(kDt, &objs));
  ASSERT_EQ(objs.size(), 3u);
  EXPECT_TRUE(objs[0] == nullptr);
  EXPECT_TRUE(objs[2] == nullptr);
  EXPECT_GE(objs[1]->track_id, 0);
  EXPECT_EQ(tracker.last_stats().untracked, 2);
  EXPECT_EQ(tracker.num_tracks(), 1u);
}

TEST(E2EObjectTrackerTest, InvalidOptionsAreSanitized) {
  E2EObjectTrackerOptions opts;
  opts.ttl_s = -1.0;
  opts.velocity_alpha = std::numeric_limits<double>::quiet_NaN();
  opts.gate_vehicle_m = 0.0;
  opts.min_hits_to_confirm = -3;
  E2EObjectTracker tracker(opts, -5);
  EXPECT_DOUBLE_EQ(tracker.options().ttl_s, 0.8);
  EXPECT_DOUBLE_EQ(tracker.options().velocity_alpha, 0.4);
  EXPECT_DOUBLE_EQ(tracker.options().gate_vehicle_m, 2.5);
  EXPECT_EQ(tracker.options().min_hits_to_confirm, 1);
  EXPECT_EQ(tracker.next_id(), 0);
}

// ---------------------------------------------------------------------------
// 3D / class-specific Kalman association.

E2EObjectTrackerOptions KalmanOff() {
  E2EObjectTrackerOptions opts;
  opts.enable_kalman_gate = false;
  return opts;
}

ObjectPtr WithZ(ObjectPtr obj, double z) {
  obj->center.z() = z;
  return obj;
}

// A box at the same xy but 5 m higher (overpass / sign gantry) must not take
// the ground object's ID. With the Kalman gate off the legacy xy-only
// association is reproduced and it does take the ID.
TEST(E2EObjectTrackerTest, KalmanGateRejectsZSeparatedObject) {
  for (const bool kalman : {true, false}) {
    E2EObjectTracker tracker(kalman ? E2EObjectTrackerOptions() : KalmanOff());
    int id = -1;
    for (int f = 0; f < 4; ++f) {
      std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
      ASSERT_TRUE(tracker.Update(f * kDt, &objs));
      id = objs[0]->track_id;
    }
    std::vector<ObjectPtr> high = {
        WithZ(MakeObj(ObjectType::VEHICLE, 10.0, 0.0), 5.5)};
    ASSERT_TRUE(tracker.Update(4 * kDt, &high));
    if (kalman) {
      EXPECT_NE(high[0]->track_id, id);
      EXPECT_EQ(tracker.last_stats().births, 1);
      EXPECT_EQ(tracker.last_stats().kalman_rejected, 1);
    } else {
      EXPECT_EQ(high[0]->track_id, id);
      EXPECT_EQ(tracker.last_stats().kalman_rejected, 0);
    }
    // Measured z is never moved.
    EXPECT_DOUBLE_EQ(high[0]->center.z(), 5.5);
  }
}

// Ground object and an elevated one stacked in xy: each keeps its own ID
// across frames even when the elevated one is listed first.
TEST(E2EObjectTrackerTest, StackedObjectsKeepSeparateIds) {
  E2EObjectTracker tracker;
  int ground = -1;
  int high = -1;
  for (int f = 0; f < 6; ++f) {
    std::vector<ObjectPtr> objs = {
        WithZ(MakeObj(ObjectType::UNKNOWN, 5.0 + 0.05 * (f % 2), 1.0), 4.0),
        MakeObj(ObjectType::UNKNOWN, 5.0, 1.0 + 0.05 * (f % 2))};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    if (f == 0) {
      high = objs[0]->track_id;
      ground = objs[1]->track_id;
      ASSERT_NE(high, ground);
    }
    EXPECT_EQ(objs[0]->track_id, high) << "frame " << f;
    EXPECT_EQ(objs[1]->track_id, ground) << "frame " << f;
  }
}

// The per-class parameters are applied by track type: the same 1.2 m z
// offset fails a tight pedestrian gate and passes a loose vehicle gate.
TEST(E2EObjectTrackerTest, KalmanGateIsClassSpecific) {
  E2EObjectTrackerOptions opts;
  opts.kalman_pedestrian.measurement_z_m = 0.15;
  opts.kalman_vehicle.measurement_z_m = 1.0;
  E2EObjectTracker tracker(opts);
  int ped = -1;
  int car = -1;
  for (int f = 0; f < 4; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::PEDESTRIAN, 0.0, 0.0),
                                   MakeObj(ObjectType::VEHICLE, 20.0, 0.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    ped = objs[0]->track_id;
    car = objs[1]->track_id;
  }
  std::vector<ObjectPtr> objs = {
      WithZ(MakeObj(ObjectType::PEDESTRIAN, 0.0, 0.0), 1.7),
      WithZ(MakeObj(ObjectType::VEHICLE, 20.0, 0.0), 1.7)};
  ASSERT_TRUE(tracker.Update(4 * kDt, &objs));
  EXPECT_NE(objs[0]->track_id, ped);
  EXPECT_EQ(objs[1]->track_id, car);
}

// For a stationary ground-level object the default 3D gate is wider than the
// legacy xy gate: a jump just inside the xy gate still matches.
TEST(E2EObjectTrackerTest, KalmanGateDoesNotTightenXyGate) {
  struct Case {
    ObjectType type;
    double jump;
  };
  // Legacy xy gates at dt = 0.1 s: 1.25 / 1.75 / 2.75 m.
  for (const Case &c : {Case{ObjectType::PEDESTRIAN, 1.2},
                        Case{ObjectType::BICYCLE, 1.7},
                        Case{ObjectType::VEHICLE, 2.7}}) {
    E2EObjectTracker tracker;
    int id = -1;
    for (int f = 0; f < 6; ++f) {
      std::vector<ObjectPtr> objs = {MakeObj(c.type, 0.0, 0.0)};
      ASSERT_TRUE(tracker.Update(f * kDt, &objs));
      id = objs[0]->track_id;
    }
    std::vector<ObjectPtr> objs = {MakeObj(c.type, 0.0, c.jump)};
    ASSERT_TRUE(tracker.Update(6 * kDt, &objs));
    EXPECT_EQ(objs[0]->track_id, id) << static_cast<int>(c.type);
  }
}

// With the gate off, Kalman parameters have no effect at all.
TEST(E2EObjectTrackerTest, KalmanOffIgnoresKalmanParameters) {
  E2EObjectTrackerOptions odd = KalmanOff();
  odd.kalman_vehicle.gate_chi2 = 1e-6;
  odd.kalman_pedestrian.measurement_xy_m = 0.05;
  E2EObjectTracker a(KalmanOff());
  E2EObjectTracker b(odd);
  for (int f = 0; f < 10; ++f) {
    const double j = (f % 3 - 1) * 0.3;
    std::vector<ObjectPtr> in_a = {
        WithZ(MakeObj(ObjectType::VEHICLE, 2.0 * f * kDt, j), 0.5 + j),
        MakeObj(ObjectType::PEDESTRIAN, 5.0 + j, 1.0),
        MakeObj(ObjectType::PEDESTRIAN, 5.6, 1.0 - j)};
    std::vector<ObjectPtr> in_b;
    for (const auto &o : in_a) {
      in_b.push_back(std::make_shared<base::Object>(*o));
    }
    ASSERT_TRUE(a.Update(f * kDt, &in_a));
    ASSERT_TRUE(b.Update(f * kDt, &in_b));
    EXPECT_EQ(Ids(in_a), Ids(in_b)) << "frame " << f;
    EXPECT_EQ(b.last_stats().kalman_rejected, 0);
  }
}

// Two pedestrians walk toward each other 0.7 m apart laterally, with
// deterministic detection jitter; one is occluded for two frames while they
// pass. Both IDs survive the crossing in both association modes, and the
// occluded one gets its ID back on the far side.
TEST(E2EObjectTrackerTest, CrossingPedestriansWithOcclusionAndJitter) {
  const double jitter[] = {0.0, 0.06, -0.05, 0.04, -0.07, 0.03, 0.05, -0.04};
  for (const bool kalman : {true, false}) {
    E2EObjectTracker tracker(kalman ? E2EObjectTrackerOptions() : KalmanOff());
    int id_a = -1;
    int id_b = -1;
    for (int f = 0; f <= 24; ++f) {
      const double t = f * kDt;
      const double j = jitter[f % 8];
      const double ax = -3.0 + 1.4 * t + j;
      const double bx = 3.0 - 1.4 * t - 0.5 * j;
      std::vector<ObjectPtr> objs = {
          MakeObj(ObjectType::PEDESTRIAN, ax, 0.0 + 0.5 * j)};
      const bool b_occluded = (f == 11 || f == 12);
      if (!b_occluded) {
        objs.push_back(MakeObj(ObjectType::PEDESTRIAN, bx, 0.7 - j));
      }
      ASSERT_TRUE(tracker.Update(t, &objs));
      if (f == 0) {
        id_a = objs[0]->track_id;
        id_b = objs[1]->track_id;
        ASSERT_NE(id_a, id_b);
      }
      EXPECT_EQ(objs[0]->track_id, id_a) << "kalman " << kalman << " f " << f;
      if (!b_occluded) {
        EXPECT_EQ(objs[1]->track_id, id_b)
            << "kalman " << kalman << " f " << f;
      }
    }
  }
}

// Measured geometry, velocity contract, and determinism also hold with the
// Kalman gate on for moving objects (default options are Kalman on).
TEST(E2EObjectTrackerTest, KalmanStateNeverWritesDetections) {
  E2EObjectTracker tracker;
  for (int f = 0; f < 10; ++f) {
    const double j = (f % 2) ? 0.2 : -0.2;
    ObjectPtr obj = WithZ(MakeObj(ObjectType::VEHICLE, 3.0 * f * kDt, j),
                          0.5 + 0.5 * j);
    const base::Object before = *obj;
    std::vector<ObjectPtr> objs = {obj};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    EXPECT_EQ(obj->center, before.center);
    EXPECT_EQ(obj->size, before.size);
    EXPECT_EQ(obj->theta, before.theta);
    EXPECT_EQ(obj->confidence, before.confidence);
    EXPECT_EQ(obj->velocity.z(), before.velocity.z());
  }
}

// A non-finite z does not break 3D gating: the detection is tracked by xy.
TEST(E2EObjectTrackerTest, NonFiniteZIsGatedInXyOnly) {
  E2EObjectTracker tracker;
  std::vector<ObjectPtr> f0 = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0)};
  ASSERT_TRUE(tracker.Update(0.0, &f0));
  for (int f = 1; f < 4; ++f) {
    std::vector<ObjectPtr> objs = {
        WithZ(MakeObj(ObjectType::VEHICLE, 10.0, 0.1 * f),
              std::numeric_limits<double>::quiet_NaN())};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    EXPECT_EQ(objs[0]->track_id, f0[0]->track_id) << "frame " << f;
    EXPECT_TRUE(std::isnan(objs[0]->center.z()));
  }
  std::vector<ObjectPtr> back = {MakeObj(ObjectType::VEHICLE, 10.0, 0.4)};
  ASSERT_TRUE(tracker.Update(4 * kDt, &back));
  EXPECT_EQ(back[0]->track_id, f0[0]->track_id);
}

// Long run with heavy duplicate-timestamp and dropout patterns keeps the
// filter finite (covariance stays usable, IDs stay stable).
TEST(E2EObjectTrackerTest, KalmanNumericallyStableOverLongRun) {
  E2EObjectTracker tracker;
  int id = -1;
  double t = 0.0;
  for (int f = 0; f < 2000; ++f) {
    // Every 7th frame repeats the timestamp; every 11th frame is dropped.
    if (f % 7 != 0) {
      t += (f % 5 == 0) ? 0.35 : 0.1;
    }
    std::vector<ObjectPtr> objs;
    if (f % 11 != 0) {
      objs.push_back(MakeObj(ObjectType::VEHICLE, 100.0 + 1e-4 * f,
                             50.0 + 0.02 * ((f % 3) - 1)));
    }
    ASSERT_TRUE(tracker.Update(t, &objs));
    if (!objs.empty()) {
      if (id < 0) {
        id = objs[0]->track_id;
      }
      EXPECT_EQ(objs[0]->track_id, id) << "frame " << f;
    }
  }
  EXPECT_EQ(tracker.num_tracks(), 1u);
}

// ---------------------------------------------------------------------------
// Class-aware oriented 3D NMS.

using base::ObjectSubType;

ObjectPtr Box(ObjectType type, ObjectSubType sub, double x, double y,
              double z, double l, double w, double h, double theta,
              float conf) {
  ObjectPtr obj = std::make_shared<base::Object>();
  obj->type = type;
  obj->sub_type = sub;
  obj->center = Eigen::Vector3d(x, y, z);
  obj->size = Eigen::Vector3f(static_cast<float>(l), static_cast<float>(w),
                              static_cast<float>(h));
  obj->theta = static_cast<float>(theta);
  obj->confidence = conf;
  return obj;
}

ObjectPtr Car(double x, double y, float conf, double theta = 0.0) {
  return Box(ObjectType::VEHICLE, ObjectSubType::CAR, x, y, 0.8, 4.5, 1.9,
             1.6, theta, conf);
}

ObjectPtr Ped(double x, double y, float conf) {
  return Box(ObjectType::PEDESTRIAN, ObjectSubType::PEDESTRIAN, x, y, 0.9,
             0.6, 0.6, 1.75, 0.0, conf);
}

ObjectPtr Cyclist(double x, double y, float conf) {
  return Box(ObjectType::BICYCLE, ObjectSubType::CYCLIST, x, y, 0.9, 1.8,
             0.6, 1.7, 0.0, conf);
}

std::vector<ObjectPtr> RunNms(std::vector<ObjectPtr> objs,
                              E2ENmsStats *stats = nullptr) {
  ApplyClassAwareNms(&objs, E2ENmsOptions(), stats);
  return objs;
}

TEST(E2EClassAwareNmsTest, OrientedIouBasics) {
  using e2e_tracker_detail::BoxIou3d;
  const auto a = Car(0.0, 0.0, 0.9);
  EXPECT_NEAR(BoxIou3d(*a, *a), 1.0, 1e-9);
  // Half-length shift: overlap is half of each box -> 1/3.
  EXPECT_NEAR(BoxIou3d(*a, *Car(2.25, 0.0, 0.9)), 1.0 / 3.0, 1e-9);
  // theta + pi is the same footprint.
  EXPECT_NEAR(BoxIou3d(*Car(0, 0, 0.9, 0.4), *Car(0, 0, 0.9, 0.4 + M_PI)),
              1.0, 1e-5);
  // Disjoint.
  EXPECT_DOUBLE_EQ(BoxIou3d(*a, *Car(10.0, 0.0, 0.9)), 0.0);
  // Same footprint, no vertical overlap.
  auto high = Car(0.0, 0.0, 0.9);
  high->center.z() += 2.0;
  EXPECT_DOUBLE_EQ(BoxIou3d(*a, *high), 0.0);
}

TEST(E2EClassAwareNmsTest, SuppressesLowerScoreDuplicateKeepsOrder) {
  auto low = Car(10.0, 0.0, 0.5f);
  auto high = Car(10.3, 0.1, 0.8f, 0.05);
  auto ped = Ped(30.0, 0.0, 0.3f);
  E2ENmsStats stats;
  const auto out = RunNms({low, high, ped}, &stats);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0], high);
  EXPECT_EQ(out[1], ped);
  EXPECT_EQ(stats.input, 3);
  EXPECT_EQ(stats.output, 2);
  EXPECT_EQ(stats.suppressed, 1);
  // Kept objects are not modified.
  EXPECT_DOUBLE_EQ(high->center.x(), 10.3);
  EXPECT_FLOAT_EQ(high->confidence, 0.8f);
}

TEST(E2EClassAwareNmsTest, AdjacentPedestriansAndCyclistsAreKept) {
  // Shoulder to shoulder: 0.45 m apart, boxes overlap by 0.15 m.
  EXPECT_EQ(RunNms({Ped(0.0, 0.0, 0.9f), Ped(0.45, 0.0, 0.5f)}).size(), 2u);
  // A small group.
  EXPECT_EQ(RunNms({Ped(0.0, 0.0, 0.9f), Ped(0.5, 0.1, 0.8f),
                    Ped(0.25, 0.5, 0.7f), Ped(-0.4, 0.4, 0.6f)})
                .size(),
            4u);
  // Two cyclists riding side by side.
  EXPECT_EQ(RunNms({Cyclist(0.0, 0.0, 0.9f), Cyclist(0.3, 0.55, 0.6f)}).size(),
            2u);
  // A true pedestrian duplicate is still removed.
  EXPECT_EQ(RunNms({Ped(0.0, 0.0, 0.9f), Ped(0.08, 0.05, 0.5f)}).size(), 1u);
}

TEST(E2EClassAwareNmsTest, RotatedBoxesUseOrientedFootprint) {
  const double q = M_PI / 4.0;
  // Two long thin boxes at 45 degrees, 0.9 m apart perpendicular to their
  // heading: their axis-aligned hulls overlap heavily, real footprints barely.
  const double nx = -std::sin(q) * 0.9;
  const double ny = std::cos(q) * 0.9;
  auto a = Box(ObjectType::VEHICLE, ObjectSubType::CAR, 0, 0, 0.8, 4.5, 1.0,
               1.6, q, 0.9f);
  auto b = Box(ObjectType::VEHICLE, ObjectSubType::CAR, nx, ny, 0.8, 4.5, 1.0,
               1.6, q, 0.5f);
  EXPECT_EQ(RunNms({a, b}).size(), 2u);
  // Same car, heading flipped by pi: duplicate.
  EXPECT_EQ(RunNms({Car(0, 0, 0.9f, 0.3), Car(0.1, 0, 0.5f, 0.3 + M_PI)})
                .size(),
            1u);
  // Same center, perpendicular heading: IoU 0.27, kept.
  EXPECT_EQ(RunNms({Car(0, 0, 0.9f, 0.0), Car(0, 0, 0.5f, M_PI / 2)}).size(),
            2u);
}

TEST(E2EClassAwareNmsTest, NeverSuppressesAcrossTypeOrSubtype) {
  // Same box, different subtype within one type.
  auto car = Car(0, 0, 0.9f);
  auto truck = Car(0, 0, 0.5f);
  truck->sub_type = ObjectSubType::TRUCK;
  EXPECT_EQ(RunNms({car, truck}).size(), 2u);
  // Same subtype, different type.
  auto odd = Car(0, 0, 0.5f);
  odd->type = ObjectType::UNKNOWN_MOVABLE;
  EXPECT_EQ(RunNms({Car(0, 0, 0.9f), odd}).size(), 2u);
  // Pedestrian inside a cyclist's box.
  auto ped = Ped(0, 0, 0.9f);
  auto cyc = Cyclist(0, 0, 0.5f);
  EXPECT_EQ(RunNms({ped, cyc}).size(), 2u);
  // Same xy, different height (overpass).
  auto high = Car(0, 0, 0.5f);
  high->center.z() += 5.0;
  EXPECT_EQ(RunNms({Car(0, 0, 0.9f), high}).size(), 2u);
}

TEST(E2EClassAwareNmsTest, NonFiniteAndNullInputsAreKeptAndInert) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto bad_center = Car(nan, 0, 0.99f);
  auto bad_conf = Car(0, 0, std::numeric_limits<float>::quiet_NaN());
  auto bad_theta = Car(0, 0, 0.99f, nan);
  auto zero_size = Car(0, 0, 0.99f);
  zero_size->size.x() = 0.0f;
  auto keep = Car(0, 0, 0.9f);
  auto dup = Car(0.1, 0, 0.5f);
  std::vector<ObjectPtr> in = {bad_center, nullptr, bad_conf, keep,
                               bad_theta, zero_size, dup};
  E2ENmsStats stats;
  const auto out = RunNms(in, &stats);
  // Only the valid duplicate is removed; invalid boxes neither suppress nor
  // get suppressed, and order is preserved.
  const std::vector<ObjectPtr> expected = {bad_center, nullptr, bad_conf,
                                           keep, bad_theta, zero_size};
  EXPECT_EQ(out, expected);
  EXPECT_EQ(stats.suppressed, 1);
  EXPECT_EQ(stats.output, 6);
  // Null vector and disabled options are no-ops.
  ApplyClassAwareNms(nullptr);
  E2ENmsOptions off;
  off.enabled = false;
  std::vector<ObjectPtr> two = {Car(0, 0, 0.9f), Car(0.1, 0, 0.5f)};
  ApplyClassAwareNms(&two, off);
  EXPECT_EQ(two.size(), 2u);
}

// Equal confidence: the surviving box depends on content, not input order.
TEST(E2EClassAwareNmsTest, EqualScoreTieIsInputOrderIndependent) {
  std::vector<ObjectPtr> base = {Car(10.0, 0.0, 0.7f), Car(10.2, 0.1, 0.7f),
                                 Car(9.9, -0.1, 0.7f), Ped(20.0, 0.0, 0.7f),
                                 Ped(20.05, 0.02, 0.7f)};
  std::vector<int> perm = {0, 1, 2, 3, 4};
  std::vector<std::vector<double>> reference;
  int runs = 0;
  do {
    std::vector<ObjectPtr> in;
    for (int i : perm) {
      in.push_back(base[i]);
    }
    const auto out = RunNms(in);
    std::vector<double> xs;
    for (const auto &o : out) {
      xs.push_back(o->center.x());
    }
    std::sort(xs.begin(), xs.end());
    if (reference.empty()) {
      reference.push_back(xs);
      EXPECT_EQ(xs.size(), 2u);
    }
    EXPECT_EQ(xs, reference[0]);
    ++runs;
  } while (std::next_permutation(perm.begin(), perm.end()));
  EXPECT_EQ(runs, 120);
}

// UTM-sized coordinates give the same decisions and IoU as near the origin.
TEST(E2EClassAwareNmsTest, UtmCoordinatesKeepPrecision) {
  using e2e_tracker_detail::BoxIou3d;
  const double ex = 448123.456;
  const double ny = 4412345.678;
  const auto a0 = Car(0.0, 0.0, 0.9f, 0.7);
  const auto b0 = Car(0.37, 0.21, 0.5f, 0.75);
  const auto a = Car(ex, ny, 0.9f, 0.7);
  const auto b = Car(ex + 0.37, ny + 0.21, 0.5f, 0.75);
  EXPECT_NEAR(BoxIou3d(*a, *b), BoxIou3d(*a0, *b0), 1e-6);
  EXPECT_EQ(RunNms({a, b}).size(), 1u);
  EXPECT_EQ(RunNms({Ped(ex, ny, 0.9f), Ped(ex + 0.45, ny, 0.8f)}).size(), 2u);
  EXPECT_EQ(RunNms({Ped(ex, ny, 0.9f), Ped(ex + 0.05, ny, 0.8f)}).size(), 1u);
}

// ---------------------------------------------------------------------------
// Coasted duplicates: the real observation wins, neighbours are kept.

// Two VAD boxes for one car create two tracks; when only one box remains,
// the other track would coast on top of it. The coasted copy is dropped,
// the real detection is untouched, and the track itself stays alive.
TEST(E2EObjectTrackerTest, CoastedDuplicateOfRealObjectIsNotEmitted) {
  E2EObjectTracker tracker;
  for (int f = 0; f < 3; ++f) {
    std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0),
                                   MakeObj(ObjectType::VEHICLE, 10.3, 0.1)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
    ASSERT_NE(objs[0]->track_id, objs[1]->track_id);
  }
  std::vector<ObjectPtr> objs = {MakeObj(ObjectType::VEHICLE, 10.1, 0.0)};
  ASSERT_TRUE(tracker.Update(3 * kDt, &objs));
  std::vector<ObjectPtr> published = objs;
  EXPECT_EQ(tracker.AppendCoasted(3 * kDt, &published), 0);
  ASSERT_EQ(published.size(), 1u);
  EXPECT_EQ(published[0], objs[0]);
  EXPECT_EQ(tracker.last_stats().coast_duplicates, 1);
  EXPECT_EQ(tracker.num_tracks(), 2u);

  // Disabled: legacy behaviour emits the coasted copy.
  E2EObjectTrackerOptions opts;
  opts.suppress_coast_duplicates = false;
  E2EObjectTracker legacy(opts);
  for (int f = 0; f < 3; ++f) {
    std::vector<ObjectPtr> two = {MakeObj(ObjectType::VEHICLE, 10.0, 0.0),
                                  MakeObj(ObjectType::VEHICLE, 10.3, 0.1)};
    ASSERT_TRUE(legacy.Update(f * kDt, &two));
  }
  std::vector<ObjectPtr> one = {MakeObj(ObjectType::VEHICLE, 10.1, 0.0)};
  ASSERT_TRUE(legacy.Update(3 * kDt, &one));
  std::vector<ObjectPtr> pub = one;
  EXPECT_EQ(legacy.AppendCoasted(3 * kDt, &pub), 1);
}

// A missed pedestrian next to a visible one, or a missed car next to a
// visible pedestrian, is still coasted.
TEST(E2EObjectTrackerTest, CoastedNeighbourOfRealObjectIsEmitted) {
  E2EObjectTracker tracker;
  auto ped = [](double x) {
    auto o = MakeObj(ObjectType::PEDESTRIAN, x, 0.0);
    o->size = Eigen::Vector3f(0.6f, 0.6f, 1.75f);
    o->sub_type = base::ObjectSubType::PEDESTRIAN;
    return o;
  };
  for (int f = 0; f < 3; ++f) {
    std::vector<ObjectPtr> objs = {ped(0.0), ped(0.5),
                                   MakeObj(ObjectType::VEHICLE, 0.0, 2.0)};
    ASSERT_TRUE(tracker.Update(f * kDt, &objs));
  }
  // The second pedestrian and the car are missed; a pedestrian stands where
  // the car was (different type: never suppresses the car's coast).
  auto in_car = ped(0.0);
  in_car->center.y() = 2.0;
  std::vector<ObjectPtr> objs = {ped(0.0), in_car};
  ASSERT_TRUE(tracker.Update(3 * kDt, &objs));
  std::vector<ObjectPtr> published = objs;
  EXPECT_EQ(tracker.AppendCoasted(3 * kDt, &published), 2);
  EXPECT_EQ(published.size(), 4u);
  EXPECT_EQ(tracker.last_stats().coast_duplicates, 0);
}

}  // namespace
}  // namespace camera
}  // namespace perception
}  // namespace apollo

int main(int argc, char** argv) {
  apollo::cyber::Init(argv[0]);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
