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
#pragma once

/**
 * Lightweight world-frame ID tracker for VAD detections.
 *
 * Call Update() once per frame after the detections are in world coordinates
 * and before they are serialized. The tracker only writes:
 *   - track_id            stable ID per physical object
 *   - tracking_time       seconds since the track was born
 *   - latest_tracked_time the frame timestamp (finite timestamps only)
 *   - velocity (x, y)     only once the track is confirmed; until then the
 *                         model velocity already in the object is kept
 * It never moves detection centers, never edits size / heading / type /
 * confidence / predicted futures, and never adds or removes detections in the
 * frame's detection list. AppendCoasted() is a separate, bounded output for
 * consumers that want continuous boxes; its objects are not measurements and
 * must not feed the obstacle-stop corridor.
 *
 * Association: per-track predicted center (constant velocity only once the
 * track is confirmed), class-compatible pairs inside a type-specific xy gate,
 * then global greedy assignment over pairs sorted by (cost, track id,
 * detection canonical rank). The canonical rank depends only on detection
 * content, so the result does not depend on input order. With
 * enable_kalman_gate (default) each track also keeps a per-class 3D
 * constant-velocity Kalman filter; a pair must additionally pass its 3D
 * chi-square gate (this rejects z-separated objects such as an overpass) and
 * cost becomes d^2 + ln|S|. The filter also estimates motion state without
 * changing the measured box or the finite-difference velocity output.
 * With enable_kalman_gate = false the association is the legacy xy one.
 *
 * ApplyClassAwareNms() is an independent helper for duplicate boxes. The
 * tracker never calls it on the frame's detection list; run it on a separate
 * published copy so the planning measurements stay unsuppressed.
 *
 * No dependency on lidar/camera frame metadata, so it works with VAD output.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <tuple>
#include <utility>
#include <vector>

#include "Eigen/Dense"

#include "modules/perception/common/base/object.h"
#include "modules/perception/common/base/object_types.h"

namespace apollo {
namespace perception {
namespace camera {

struct E2ENmsOptions {
  // NMS is deliberately class-aware: a pedestrian must never suppress a
  // bicycle, and two adjacent objects of different classes may overlap.
  bool enabled = true;
  double vehicle_iou = 0.45;
  double pedestrian_iou = 0.35;
  double bicycle_iou = 0.30;
  double motorcycle_iou = 0.30;
  double traffic_cone_iou = 0.25;
  double unknown_iou = 0.40;
  // IoU alone is too eager for adjacent people whose boxes overlap. Require
  // duplicate candidates to also have nearby centers. These limits are in
  // meters and are deliberately tighter than the association gates.
  double vehicle_center_m = 1.0;
  double pedestrian_center_m = 0.35;
  double bicycle_center_m = 0.55;
  double motorcycle_center_m = 0.55;
  double traffic_cone_center_m = 0.35;
  double unknown_center_m = 0.75;
};

struct E2ENmsStats {
  int input = 0;
  int output = 0;
  int suppressed = 0;
};

namespace e2e_tracker_detail {

inline double Cross2d(const Eigen::Vector2d &a, const Eigen::Vector2d &b,
                      const Eigen::Vector2d &c) {
  const Eigen::Vector2d ab = b - a;
  const Eigen::Vector2d ac = c - a;
  return ab.x() * ac.y() - ab.y() * ac.x();
}

inline double PolygonArea(const std::vector<Eigen::Vector2d> &poly) {
  if (poly.size() < 3) {
    return 0.0;
  }
  double area = 0.0;
  for (size_t i = 0; i < poly.size(); ++i) {
    const auto &a = poly[i];
    const auto &b = poly[(i + 1) % poly.size()];
    area += a.x() * b.y() - b.x() * a.y();
  }
  return std::fabs(area) * 0.5;
}

inline std::vector<Eigen::Vector2d> BoxFootprint(
    const base::Object &obj, const Eigen::Vector2d &origin) {
  const double hx = 0.5 * static_cast<double>(obj.size.x());
  const double hy = 0.5 * static_cast<double>(obj.size.y());
  const double c = std::cos(static_cast<double>(obj.theta));
  const double s = std::sin(static_cast<double>(obj.theta));
  const Eigen::Vector2d local[4] = {{-hx, -hy}, {hx, -hy},
                                    {hx, hy}, {-hx, hy}};
  const Eigen::Vector2d center(obj.center.x() - origin.x(),
                               obj.center.y() - origin.y());
  std::vector<Eigen::Vector2d> out;
  out.reserve(4);
  for (const auto &p : local) {
    out.emplace_back(c * p.x() - s * p.y() + center.x(),
                     s * p.x() + c * p.y() + center.y());
  }
  return out;
}

inline double BoxCenterDistance(const base::Object &a,
                                const base::Object &b) {
  const double dx = a.center.x() - b.center.x();
  const double dy = a.center.y() - b.center.y();
  return std::hypot(dx, dy);
}

inline std::vector<Eigen::Vector2d> ClipPolygon(
    const std::vector<Eigen::Vector2d> &subject,
    const Eigen::Vector2d &edge_a, const Eigen::Vector2d &edge_b) {
  std::vector<Eigen::Vector2d> out;
  if (subject.empty()) {
    return out;
  }
  // Sutherland-Hodgman against the left side of a CCW edge. Points are
  // already relative to a local origin, so the tolerance is in meters^2.
  const auto side = [&](const Eigen::Vector2d &p) {
    return Cross2d(edge_a, edge_b, p);
  };
  const auto inside = [&](const Eigen::Vector2d &p) {
    return side(p) >= -1e-9;
  };
  const auto intersect = [&](const Eigen::Vector2d &a,
                             const Eigen::Vector2d &b) -> Eigen::Vector2d {
    // Signed distances have opposite sign here, so the denominator is
    // nonzero except for points within tolerance of the edge.
    const double sa = side(a);
    const double sb = side(b);
    const double den = sa - sb;
    if (std::fabs(den) < 1e-15) {
      return b;
    }
    const double t = std::max(0.0, std::min(1.0, sa / den));
    return a + t * (b - a);
  };
  Eigen::Vector2d previous = subject.back();
  bool previous_inside = inside(previous);
  for (const auto &current : subject) {
    const bool current_inside = inside(current);
    if (current_inside != previous_inside) {
      out.push_back(intersect(previous, current));
    }
    if (current_inside) {
      out.push_back(current);
    }
    previous = current;
    previous_inside = current_inside;
  }
  return out;
}

inline bool NmsBoxValid(const base::Object &o) {
  return o.center.allFinite() && o.size.allFinite() &&
         std::isfinite(o.theta) && std::isfinite(o.confidence) &&
         (o.size.array() > 0.05f).all();
}

inline bool IsPedestrianSizedCone(const base::Object& object) {
  return object.sub_type == base::ObjectSubType::TRAFFICCONE &&
         NmsBoxValid(object) && object.size.z() >= 1.0f &&
         object.size.z() <= 2.5f && object.size.head<2>().maxCoeff() <= 1.0f;
}

// Oriented footprint intersection times vertical overlap over union volume.
// Coordinates are shifted to a's center before clipping so UTM-sized
// eastings/northings (~1e5..1e6 m) do not lose sub-centimeter precision in
// the cross products.
inline double BoxIou3d(const base::Object &a, const base::Object &b) {
  if (!NmsBoxValid(a) || !NmsBoxValid(b)) {
    return 0.0;
  }
  const Eigen::Vector2d origin(a.center.x(), a.center.y());
  auto intersection = BoxFootprint(a, origin);
  const auto clip = BoxFootprint(b, origin);
  for (size_t i = 0; i < clip.size() && !intersection.empty(); ++i) {
    intersection = ClipPolygon(intersection, clip[i],
                                clip[(i + 1) % clip.size()]);
  }
  const double overlap_area = PolygonArea(intersection);
  const double az = 0.5 * static_cast<double>(a.size.z());
  const double bz = 0.5 * static_cast<double>(b.size.z());
  const double z_low = std::max(a.center.z() - az, b.center.z() - bz);
  const double z_high = std::min(a.center.z() + az, b.center.z() + bz);
  const double overlap_volume = overlap_area * std::max(0.0, z_high - z_low);
  const double volume_a = static_cast<double>(a.size.x()) *
                          static_cast<double>(a.size.y()) * 2.0 * az;
  const double volume_b = static_cast<double>(b.size.x()) *
                          static_cast<double>(b.size.y()) * 2.0 * bz;
  const double union_volume = volume_a + volume_b - overlap_volume;
  if (!(union_volume > 1e-9) || !std::isfinite(overlap_volume)) {
    return 0.0;
  }
  return std::max(0.0, std::min(1.0, overlap_volume / union_volume));
}

struct NmsLimits {
  double iou;
  double center_m;
};

inline double ValidIouOr(double v, double fallback) {
  return (std::isfinite(v) && v > 0.0 && v <= 1.0) ? v : fallback;
}

inline double ValidMetersOr(double v, double fallback) {
  return (std::isfinite(v) && v > 0.0) ? v : fallback;
}

inline NmsLimits NmsLimitsFor(base::ObjectSubType subtype,
                              const E2ENmsOptions &options) {
  const E2ENmsOptions def;
  switch (subtype) {
    case base::ObjectSubType::PEDESTRIAN:
      return {ValidIouOr(options.pedestrian_iou, def.pedestrian_iou),
              ValidMetersOr(options.pedestrian_center_m,
                            def.pedestrian_center_m)};
    case base::ObjectSubType::CYCLIST:
    case base::ObjectSubType::TRICYCLIST:
      return {ValidIouOr(options.bicycle_iou, def.bicycle_iou),
              ValidMetersOr(options.bicycle_center_m, def.bicycle_center_m)};
    case base::ObjectSubType::MOTORCYCLIST:
      return {ValidIouOr(options.motorcycle_iou, def.motorcycle_iou),
              ValidMetersOr(options.motorcycle_center_m,
                            def.motorcycle_center_m)};
    case base::ObjectSubType::TRAFFICCONE:
      return {ValidIouOr(options.traffic_cone_iou, def.traffic_cone_iou),
              ValidMetersOr(options.traffic_cone_center_m,
                            def.traffic_cone_center_m)};
    case base::ObjectSubType::CAR:
    case base::ObjectSubType::VAN:
    case base::ObjectSubType::TRUCK:
    case base::ObjectSubType::BUS:
      return {ValidIouOr(options.vehicle_iou, def.vehicle_iou),
              ValidMetersOr(options.vehicle_center_m, def.vehicle_center_m)};
    default:
      return {ValidIouOr(options.unknown_iou, def.unknown_iou),
              ValidMetersOr(options.unknown_center_m, def.unknown_center_m)};
  }
}

// Higher confidence first. Equal confidence falls back to a content key so
// the kept box does not depend on input order; the index only separates
// byte-identical boxes, where either choice gives the same output content.
inline bool NmsScoreOrder(const base::Object &a, const base::Object &b,
                          int ia, int ib) {
  if (a.confidence != b.confidence) {
    return a.confidence > b.confidence;
  }
  const auto key = [](const base::Object &o, int i) {
    return std::make_tuple(o.center.x(), o.center.y(), o.center.z(),
                           static_cast<int>(o.type),
                           static_cast<int>(o.sub_type), o.size.x(),
                           o.size.y(), o.size.z(), o.theta, o.track_id, i);
  };
  return key(a, ia) < key(b, ib);
}

// Geometry part of the duplicate test, with `a`'s class limits. Callers check
// class compatibility.
inline bool NmsGeometryDuplicate(const base::Object &a, const base::Object &b,
                                 const E2ENmsOptions &options) {
  const NmsLimits limits = NmsLimitsFor(a.sub_type, options);
  if (!(BoxCenterDistance(a, b) <= limits.center_m)) {
    return false;
  }
  const double iou = BoxIou3d(a, b);
  return iou > 0.0 && iou >= limits.iou;
}

inline bool NmsIsDuplicate(const base::Object &keep,
                           const base::Object &candidate,
                           const E2ENmsOptions &options) {
  if (keep.type != candidate.type || keep.sub_type != candidate.sub_type) {
    return false;
  }
  return NmsGeometryDuplicate(keep, candidate, options);
}

}  // namespace e2e_tracker_detail

// Class-aware oriented 3D NMS. The vector keeps its original order; only
// lower-confidence duplicate boxes are removed. Invalid/null objects are kept
// for the existing tracker safety path rather than silently discarded.
inline void ApplyClassAwareNms(std::vector<base::ObjectPtr> *objects,
                               const E2ENmsOptions &options = E2ENmsOptions(),
                               E2ENmsStats *stats = nullptr) {
  if (stats != nullptr) {
    *stats = E2ENmsStats();
    stats->input = objects == nullptr ? 0 : static_cast<int>(objects->size());
  }
  if (objects == nullptr || !options.enabled || objects->size() < 2) {
    if (stats != nullptr && objects != nullptr) {
      stats->output = static_cast<int>(objects->size());
    }
    return;
  }
  std::vector<int> order;
  order.reserve(objects->size());
  for (int i = 0; i < static_cast<int>(objects->size()); ++i) {
    const auto &obj = (*objects)[i];
    if (obj != nullptr && e2e_tracker_detail::NmsBoxValid(*obj)) {
      order.push_back(i);
    }
  }
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    const auto &oa = *(*objects)[a];
    const auto &ob = *(*objects)[b];
    return e2e_tracker_detail::NmsScoreOrder(oa, ob, a, b);
  });
  std::vector<bool> suppressed(objects->size(), false);
  for (size_t i = 0; i < order.size(); ++i) {
    const int keep_index = order[i];
    if (suppressed[keep_index]) {
      continue;
    }
    const auto &keep = *(*objects)[keep_index];
    for (size_t j = i + 1; j < order.size(); ++j) {
      const int candidate_index = order[j];
      if (suppressed[candidate_index]) {
        continue;
      }
      if (e2e_tracker_detail::NmsIsDuplicate(
              keep, *(*objects)[candidate_index], options)) {
        suppressed[candidate_index] = true;
      }
    }
  }
  std::vector<base::ObjectPtr> kept;
  kept.reserve(objects->size());
  for (size_t i = 0; i < objects->size(); ++i) {
    if (!suppressed[i]) {
      kept.push_back(std::move((*objects)[i]));
    }
  }
  if (stats != nullptr) {
    stats->output = static_cast<int>(kept.size());
    stats->suppressed = static_cast<int>(objects->size() - kept.size());
  }
  *objects = std::move(kept);
}

// Per-class constant-velocity Kalman parameters (1-sigma values).
struct E2EKalmanClassParams {
  // Detection center noise. Floored at 0.05 m by option sanitizing.
  double measurement_xy_m = 0.8;
  double measurement_z_m = 0.6;
  // White-acceleration process noise, horizontal and vertical.
  double process_accel_mps2 = 4.0;
  double process_accel_z_mps2 = 1.0;
  // Velocity starts at zero (the model velocity is not trusted) with this
  // uncertainty, roughly the class's plausible speed.
  double initial_velocity_mps = 8.0;
  // 3-DoF chi-square gate on the innovation. 16.27 is the 99.9% quantile.
  double gate_chi2 = 16.27;
};

inline E2EKalmanClassParams MakeE2EKalmanClassParams(
    double measurement_xy_m, double measurement_z_m,
    double process_accel_mps2, double initial_velocity_mps) {
  E2EKalmanClassParams p;
  p.measurement_xy_m = measurement_xy_m;
  p.measurement_z_m = measurement_z_m;
  p.process_accel_mps2 = process_accel_mps2;
  p.initial_velocity_mps = initial_velocity_mps;
  return p;
}

struct E2EObjectTrackerOptions {
  // A track not matched for longer than this is dropped. VAD detections on
  // this vehicle flicker: a real object can drop out for several frames at
  // ~9 Hz. At 0.5 s most tracks died after one short gap and the same object
  // came back with a new ID; 0.8 s keeps the ID across those gaps without
  // holding it long enough to hand it to an unrelated object.
  double ttl_s = 0.8;
  // Timestamps within this tolerance count as the same frame time.
  double time_epsilon_s = 1e-6;
  // A timestamp earlier than the last one by more than time_epsilon_s is
  // treated as a replay rewind and resets all tracks.

  // Base association gate (xy, meters) per object type.
  double gate_pedestrian_m = 1.0;
  double gate_bicycle_m = 1.5;
  double gate_vehicle_m = 2.5;
  double gate_unknown_m = 1.5;
  // Gate growth per second since the track was last seen. Must cover the
  // distance a real object can travel while the detection flickers.
  double gate_growth_mps = 2.5;

  // Constant-velocity Kalman association. The state is [x,y,z,vx,vy,vz] in
  // world coordinates and is used only to gate and rank candidate pairs; it
  // never changes a detection. When enabled, a pair must pass both the xy
  // gate above (unchanged legacy bound) and a 3D chi-square gate, and pairs
  // are ranked by the Gaussian negative log-likelihood d^2 + ln|S| instead of
  // xy distance. When disabled, association is exactly the legacy one.
  bool enable_kalman_gate = true;
  E2EKalmanClassParams kalman_pedestrian =
      MakeE2EKalmanClassParams(0.65, 0.5, 3.0, 3.0);
  E2EKalmanClassParams kalman_bicycle =
      MakeE2EKalmanClassParams(0.75, 0.5, 4.0, 8.0);
  E2EKalmanClassParams kalman_vehicle =
      MakeE2EKalmanClassParams(1.00, 0.6, 5.0, 15.0);
  E2EKalmanClassParams kalman_unknown =
      MakeE2EKalmanClassParams(1.10, 0.7, 4.0, 10.0);

  // Finite-difference velocity is used only when the per-track dt is inside
  // [min_velocity_dt_s, max_velocity_dt_s].
  double min_velocity_dt_s = 0.03;
  double max_velocity_dt_s = 0.6;
  // Finite-difference speed above this is rejected as an association outlier.
  double max_speed_mps = 40.0;
  // A sample that differs from the current estimate by more than this
  // de-confirms the velocity (model velocity passes through again).
  double max_velocity_innovation_mps = 5.0;
  // EMA weight of a new velocity sample, in (0, 1].
  double velocity_alpha = 0.4;

  // Confirmation needed before the tracker overwrites object velocity.
  int min_hits_to_confirm = 3;
  int min_velocity_updates_to_confirm = 3;
  // Set false to only assign IDs and never touch velocity.
  bool override_velocity_when_confirmed = true;

  // Track continuity output. VAD drops a real object for one or two frames at
  // ~9 Hz, which makes published boxes blink. AppendCoasted() re-emits a
  // missed track as a new object for at most max_coast_s so the consumer sees
  // a continuous track. Coasted boxes retain the last measurement time so
  // callers can require a fresh observation before beginning a maneuver.
  bool emit_coasted = true;
  double max_coast_s = 0.3;
  // A track needs at least this many observations before it may be coasted;
  // keeps one-off false positives from being extended.
  int min_hits_to_coast = 2;
  // A coasted box is not appended when a real detection already in the
  // output list is a duplicate of it (compatible type, close center, and
  // oriented 3D IoU over the class threshold below). Only the coasted box is
  // dropped; real detections are never removed, and coasted tracks next to
  // (but not overlapping) a detection are still emitted.
  bool suppress_coast_duplicates = true;
  E2ENmsOptions coast_duplicate_nms;
};

struct E2EObjectTrackerStats {
  int detections = 0;
  int matched = 0;
  int births = 0;
  int untracked = 0;  // null or non-finite detections given a one-off ID
  int expired = 0;
  int coasting = 0;   // live tracks not matched this frame (not emitted)
  int emitted_coasted = 0;  // coasted objects appended this frame
  int coast_duplicates = 0;  // coasted objects skipped as real duplicates
  int kalman_rejected = 0;   // xy-gated pairs rejected by the 3D gate
  int velocity_overrides = 0;
  bool reset = false;
  bool duplicate_timestamp = false;
  bool timestamp_valid = true;
};

class E2EObjectTracker {
 public:
  explicit E2EObjectTracker(
      const E2EObjectTrackerOptions &options = E2EObjectTrackerOptions(),
      int first_id = 0)
      : options_(Sanitize(options)), next_id_(std::max(first_id, 0)) {}

  /**
   * Assigns track IDs (and confirmed velocity) to `objects` in place.
   * Returns false when the timestamp is not finite; in that case all tracks
   * are cleared, every detection gets a fresh one-off ID, and
   * latest_tracked_time is left unchanged. A null `objects` is an empty frame.
   * The current blocking track can be matched across a longer detection gap.
   * Weak measurements of a blocking pedestrian may receive its ID without
   * moving the association state used to recognize the pedestrian later.
   */
  bool Update(double timestamp, std::vector<base::ObjectPtr> *objects,
              const base::Object* blocker = nullptr,
              double obstacle_stop_min_confidence = 0.0) {
    stats_ = E2EObjectTrackerStats();
    std::vector<base::ObjectPtr> empty;
    std::vector<base::ObjectPtr> &objs = objects ? *objects : empty;
    stats_.detections = static_cast<int>(objs.size());

    if (!std::isfinite(timestamp)) {
      stats_.timestamp_valid = false;
      Reset();
      stats_.reset = true;
      for (auto &obj : objs) {
        ++stats_.untracked;
        if (obj) {
          obj->track_id = NextId();
          obj->tracking_time = 0.0;
        }
      }
      return false;
    }

    if (has_last_timestamp_) {
      const double frame_dt = timestamp - last_timestamp_;
      if (frame_dt < -options_.time_epsilon_s) {
        // Replay rewind.
        Reset();
        stats_.reset = true;
      } else if (frame_dt <= options_.time_epsilon_s) {
        stats_.duplicate_timestamp = true;
      }
    }

    ExpireTracks(timestamp, blocker);
    const int blocking_pedestrian_id =
        blocker && blocker->type == base::ObjectType::PEDESTRIAN
            ? blocker->track_id
            : -1;

    // Split detections into trackable and untrackable ones.
    std::vector<int> valid;
    valid.reserve(objs.size());
    for (int i = 0; i < static_cast<int>(objs.size()); ++i) {
      const auto &obj = objs[i];
      if (obj && std::isfinite(obj->center.x()) &&
          std::isfinite(obj->center.y())) {
        valid.push_back(i);
      }
    }
    // Canonical order by content so that input order does not matter.
    std::sort(valid.begin(), valid.end(), [&objs](int a, int b) {
      return DetectionLess(*objs[a], *objs[b], a, b);
    });
    std::vector<int> rank_of(objs.size(), -1);
    for (int r = 0; r < static_cast<int>(valid.size()); ++r) {
      rank_of[valid[r]] = r;
    }

    // Candidate pairs inside the gate. `cost` is the xy distance to the
    // legacy prediction when the Kalman gate is off, and the Gaussian
    // negative log-likelihood of the 3D innovation when it is on. The
    // blocking pedestrian may use a nearby cone label after normal pairs.
    struct Pair {
      bool pedestrian_alias;
      double cost;
      int track_id;
      int det_rank;
      size_t track_index;
      int det_index;
    };
    std::vector<Pair> pairs;
    for (size_t t = 0; t < tracks_.size(); ++t) {
      const Track &trk = tracks_[t];
      const bool blocking_pedestrian = trk.id == blocking_pedestrian_id;
      const double dt = std::max(timestamp - trk.last_seen, 0.0);
      const double dt_pred = std::min(dt, options_.ttl_s);
      // Legacy xy gate: last observed center, moved with the tracker
      // velocity only once the track is confirmed.
      Eigen::Vector2d pred_xy = trk.center;
      if (Confirmed(trk)) {
        pred_xy += trk.velocity * dt_pred;
      }
      const double gate =
          GateFor(trk.type) + options_.gate_growth_mps * dt_pred;
      const bool use_kalman =
          options_.enable_kalman_gate && trk.kalman_initialized;
      KalmanPrediction kalman;
      if (use_kalman) {
        kalman = PredictKalman(trk, timestamp);
      }
      for (int r = 0; r < static_cast<int>(valid.size()); ++r) {
        const base::Object &det = *objs[valid[r]];
        const bool pedestrian_alias =
            blocking_pedestrian &&
            e2e_tracker_detail::IsPedestrianSizedCone(det);
        const bool compatible = blocking_pedestrian
                                    ? det.type == base::ObjectType::PEDESTRIAN
                                    : TypesCompatible(trk.type, det.type);
        if (!compatible && !pedestrian_alias) {
          continue;
        }
        const double d = (Center2d(det) - pred_xy).norm();
        double cost = d;
        if (pedestrian_alias) {
          // A tall cone label can be a continuation of the blocking person.
          // Use a tight gate around the last measurement or the latched box
          // so a distant cone cannot use the growing prediction gate.
          constexpr double kAliasDistanceM = 1.4;
          constexpr double kAliasHeightDeltaM = 0.6;
          const double to_last = (Center2d(det) - trk.center).norm();
          const double to_blocker =
              e2e_tracker_detail::BoxCenterDistance(det, *blocker);
          const bool near_track =
              to_last <= kAliasDistanceM &&
              std::abs(det.center.z() - trk.center_z) <= kAliasHeightDeltaM;
          const bool near_blocker =
              to_blocker <= kAliasDistanceM &&
              std::abs(det.center.z() - blocker->center.z()) <= kAliasHeightDeltaM;
          if (!near_track && !near_blocker) {
            continue;
          }
          cost = near_track ? to_last : to_blocker;
        } else if (!std::isfinite(d) || d > gate) {
          continue;
        } else if (use_kalman && !KalmanGateCost(trk, kalman, det, &cost)) {
          ++stats_.kalman_rejected;
          continue;
        }
        pairs.push_back({pedestrian_alias, cost, trk.id, r, t, valid[r]});
      }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair &a, const Pair &b) {
      return std::tie(a.pedestrian_alias, a.cost, a.track_id, a.det_rank) <
             std::tie(b.pedestrian_alias, b.cost, b.track_id, b.det_rank);
    });

    std::vector<bool> track_used(tracks_.size(), false);
    std::vector<bool> det_used(objs.size(), false);
    for (const Pair &p : pairs) {
      if (track_used[p.track_index] || det_used[p.det_index]) {
        continue;
      }
      track_used[p.track_index] = true;
      det_used[p.det_index] = true;
      auto& track = tracks_[p.track_index];
      auto* detection = objs[p.det_index].get();
      if (track.id == blocking_pedestrian_id &&
          !(detection->confidence >= obstacle_stop_min_confidence)) {
        WriteOutputs(timestamp, track, detection);
      } else {
        UpdateTrack(timestamp, &track, detection);
      }
      ++stats_.matched;
    }
    for (size_t t = 0; t < tracks_.size(); ++t) {
      if (!track_used[t]) {
        ++stats_.coasting;
      }
    }

    // Births in canonical order so new IDs are input-order independent.
    for (int idx : valid) {
      if (det_used[idx]) {
        continue;
      }
      base::Object *det = objs[idx].get();
      Track trk;
      trk.id = NextId();
      trk.type = det->type;
      trk.center = Center2d(*det);
      trk.ref_center = trk.center;
      trk.ref_time = timestamp;
      trk.first_seen = timestamp;
      trk.last_seen = timestamp;
      trk.hits = 1;
      InitializeKalman(&trk, *det, timestamp);
      tracks_.push_back(trk);
      WriteOutputs(timestamp, tracks_.back(), det);
      CopyObserved(*det, &tracks_.back());
      ++stats_.births;
    }

    // Null / non-finite detections: one-off ID, no track, velocity untouched.
    for (int i = 0; i < static_cast<int>(objs.size()); ++i) {
      if (rank_of[i] >= 0) {
        continue;
      }
      ++stats_.untracked;
      if (objs[i]) {
        objs[i]->track_id = NextId();
        objs[i]->tracking_time = 0.0;
        objs[i]->latest_tracked_time = timestamp;
      }
    }

    if (!has_last_timestamp_ || stats_.reset ||
        timestamp > last_timestamp_) {
      last_timestamp_ = timestamp;
    }
    has_last_timestamp_ = true;
    return true;
  }

  /**
   * Appends one object per track that was missed this frame, for at most
   * min(options.max_coast_s, options.ttl_s) since its last observation.
   * Call after Update(). Centers are predicted with the tracker velocity
   * only when the track is confirmed. Bypass occupancy checks use the full
   * track lifetime, including tentative tracks, without affecting publication
   * statistics.
   */
  int AppendCoasted(double timestamp, std::vector<base::ObjectPtr> *out,
                    bool for_bypass = false) {
    if (out == nullptr || (!for_bypass && !options_.emit_coasted) ||
        !std::isfinite(timestamp)) {
      return 0;
    }
    const double limit =
        (for_bypass ? options_.ttl_s
                    : std::min(options_.max_coast_s, options_.ttl_s)) +
        options_.time_epsilon_s;
    int emitted = 0;
    // Only objects already in the list (real detections) are duplicate
    // candidates; coasted objects never suppress each other.
    const size_t num_real = out->size();
    for (const Track &trk : tracks_) {
      const double dt = timestamp - trk.last_seen;
      if (!(dt > options_.time_epsilon_s) || dt > limit) {
        continue;
      }
      if (!for_bypass && trk.hits < options_.min_hits_to_coast) {
        continue;
      }
      base::ObjectPtr obj(new base::Object());
      obj->track_id = trk.id;
      obj->tracking_time = std::max(timestamp - trk.first_seen, 0.0);
      // Latest real measurement time, not this coasted frame.
      obj->latest_tracked_time = trk.last_seen;
      obj->type = trk.type;
      obj->sub_type = trk.sub_type;
      obj->theta = trk.theta;
      obj->size = trk.size;
      obj->direction = Eigen::Vector3f(std::cos(trk.theta),
                                       std::sin(trk.theta), 0.0f);
      Eigen::Vector2d center = trk.center;
      if (Confirmed(trk)) {
        center += trk.velocity * dt;
      }
      obj->center = Eigen::Vector3d(center.x(), center.y(), trk.center_z);
      obj->velocity = trk.last_velocity;
      obj->motion_state = ObservedMotionState(trk);
      obj->confidence = trk.confidence;
      obj->drops = trk.drops;
      obj->drop_num = trk.drop_num;
      if (Confirmed(trk) && obj->drop_num > 0) {
        const Eigen::Vector3d coast_delta(
            trk.velocity.x() * dt, trk.velocity.y() * dt, 0.0);
        for (size_t i = 0; i < obj->drop_num && i < obj->drops.size(); ++i) {
          obj->drops[i] += coast_delta;
        }
      }
      if (options_.suppress_coast_duplicates &&
          DuplicatesRealObject(*obj, *out, num_real)) {
        // The object is visible this frame under another ID (the detection
        // jittered outside the gate). Prefer the real box over a predicted
        // one; the track stays alive and may still reclaim later frames.
        if (!for_bypass) {
          ++stats_.coast_duplicates;
        }
        continue;
      }
      out->push_back(obj);
      ++emitted;
    }
    if (!for_bypass) {
      stats_.emitted_coasted += emitted;
    }
    return emitted;
  }

  /** Clears tracks and time history. The ID counter keeps increasing. */
  void Reset() {
    ClearTracks();
    ++reset_count_;
  }

  size_t num_tracks() const { return tracks_.size(); }
  int next_id() const { return next_id_; }
  int reset_count() const { return reset_count_; }
  bool has_last_timestamp() const { return has_last_timestamp_; }
  double last_timestamp() const { return last_timestamp_; }
  const E2EObjectTrackerStats &last_stats() const { return stats_; }
  const E2EObjectTrackerOptions &options() const { return options_; }

 private:
  struct Track {
    int id = -1;
    base::ObjectType type = base::ObjectType::UNKNOWN;
    Eigen::Vector2d center = Eigen::Vector2d::Zero();  // last observed, xy
    // Last observed geometry, kept for coasted output only.
    double center_z = 0.0;
    Eigen::Vector3f size = Eigen::Vector3f::Zero();
    float theta = 0.0f;
    base::ObjectSubType sub_type = base::ObjectSubType::UNKNOWN;
    float confidence = 0.0f;
    Eigen::Vector3f last_velocity = Eigen::Vector3f::Zero();
    std::array<Eigen::Vector3d, 100> drops;
    std::size_t drop_num = 0;
    // Start point of the next finite-difference velocity sample.
    Eigen::Vector2d ref_center = Eigen::Vector2d::Zero();
    double ref_time = 0.0;
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    bool has_velocity = false;
    int velocity_updates = 0;
    // Constant-velocity 3D Kalman state for association and motion state.
    // Detection geometry and published velocity are kept separate.
    Eigen::Matrix<double, 6, 1> kalman_state =
        Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> kalman_covariance =
        Eigen::Matrix<double, 6, 6>::Identity();
    bool kalman_initialized = false;
    // Time of the last Kalman correction; prediction runs from here, not
    // from last_seen, so correction order inside UpdateTrack cannot zero dt.
    double kalman_time = 0.0;
    int hits = 0;
    double first_seen = 0.0;
    double last_seen = 0.0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  static double PositiveOr(double v, double fallback) {
    return (std::isfinite(v) && v > 0.0) ? v : fallback;
  }
  static double NonNegativeOr(double v, double fallback) {
    return (std::isfinite(v) && v >= 0.0) ? v : fallback;
  }

  static E2EKalmanClassParams SanitizeKalman(
      const E2EKalmanClassParams &in, const E2EKalmanClassParams &fallback) {
    E2EKalmanClassParams out = in;
    // Floor the noise terms so the innovation covariance stays well
    // conditioned even for a user-supplied tiny sigma.
    out.measurement_xy_m = std::max(
        PositiveOr(in.measurement_xy_m, fallback.measurement_xy_m), 0.05);
    out.measurement_z_m = std::max(
        PositiveOr(in.measurement_z_m, fallback.measurement_z_m), 0.05);
    out.process_accel_mps2 = std::max(
        PositiveOr(in.process_accel_mps2, fallback.process_accel_mps2), 0.01);
    out.process_accel_z_mps2 =
        std::max(PositiveOr(in.process_accel_z_mps2,
                            fallback.process_accel_z_mps2),
                 0.01);
    out.initial_velocity_mps = std::max(
        PositiveOr(in.initial_velocity_mps, fallback.initial_velocity_mps),
        0.1);
    out.gate_chi2 = PositiveOr(in.gate_chi2, fallback.gate_chi2);
    return out;
  }

  static E2EObjectTrackerOptions Sanitize(const E2EObjectTrackerOptions &in) {
    const E2EObjectTrackerOptions def;
    E2EObjectTrackerOptions o = in;
    o.ttl_s = PositiveOr(in.ttl_s, def.ttl_s);
    o.time_epsilon_s = NonNegativeOr(in.time_epsilon_s, def.time_epsilon_s);
    o.gate_pedestrian_m =
        PositiveOr(in.gate_pedestrian_m, def.gate_pedestrian_m);
    o.gate_bicycle_m = PositiveOr(in.gate_bicycle_m, def.gate_bicycle_m);
    o.gate_vehicle_m = PositiveOr(in.gate_vehicle_m, def.gate_vehicle_m);
    o.gate_unknown_m = PositiveOr(in.gate_unknown_m, def.gate_unknown_m);
    o.gate_growth_mps = NonNegativeOr(in.gate_growth_mps, def.gate_growth_mps);
    o.kalman_pedestrian =
        SanitizeKalman(in.kalman_pedestrian, def.kalman_pedestrian);
    o.kalman_bicycle = SanitizeKalman(in.kalman_bicycle, def.kalman_bicycle);
    o.kalman_vehicle = SanitizeKalman(in.kalman_vehicle, def.kalman_vehicle);
    o.kalman_unknown = SanitizeKalman(in.kalman_unknown, def.kalman_unknown);
    o.min_velocity_dt_s =
        std::max(PositiveOr(in.min_velocity_dt_s, def.min_velocity_dt_s),
                 o.time_epsilon_s);
    o.max_velocity_dt_s =
        std::max(PositiveOr(in.max_velocity_dt_s, def.max_velocity_dt_s),
                 o.min_velocity_dt_s);
    o.max_speed_mps = PositiveOr(in.max_speed_mps, def.max_speed_mps);
    o.max_velocity_innovation_mps = PositiveOr(
        in.max_velocity_innovation_mps, def.max_velocity_innovation_mps);
    o.velocity_alpha = PositiveOr(in.velocity_alpha, def.velocity_alpha);
    o.velocity_alpha = std::min(o.velocity_alpha, 1.0);
    o.min_hits_to_confirm = std::max(in.min_hits_to_confirm, 1);
    o.min_velocity_updates_to_confirm =
        std::max(in.min_velocity_updates_to_confirm, 1);
    o.max_coast_s = PositiveOr(in.max_coast_s, def.max_coast_s);
    o.min_hits_to_coast = std::max(in.min_hits_to_coast, 1);
    return o;
  }

  static Eigen::Vector2d Center2d(const base::Object &obj) {
    return Eigen::Vector2d(obj.center.x(), obj.center.y());
  }

  static void CopyObserved(const base::Object &det, Track *trk) {
    trk->center_z = det.center.z();
    trk->size = det.size;
    trk->theta = det.theta;
    trk->sub_type = det.sub_type;
    trk->confidence = det.confidence;
    trk->last_velocity = det.velocity;
    trk->drops = det.drops;
    trk->drop_num = det.drop_num;
  }

  static bool IsUnknownMovable(base::ObjectType t) {
    return t == base::ObjectType::UNKNOWN ||
           t == base::ObjectType::UNKNOWN_MOVABLE;
  }

  bool DuplicatesRealObject(const base::Object &coasted,
                            const std::vector<base::ObjectPtr> &out,
                            size_t num_real) const {
    for (size_t i = 0; i < num_real && i < out.size(); ++i) {
      const auto &real = out[i];
      if (real == nullptr || !TypesCompatible(coasted.type, real->type)) {
        continue;
      }
      if (e2e_tracker_detail::NmsGeometryDuplicate(
              coasted, *real, options_.coast_duplicate_nms)) {
        return true;
      }
    }
    return false;
  }

  static bool TypesCompatible(base::ObjectType a, base::ObjectType b) {
    return a == b || (IsUnknownMovable(a) && IsUnknownMovable(b));
  }

  double GateFor(base::ObjectType t) const {
    switch (t) {
      case base::ObjectType::PEDESTRIAN:
        return options_.gate_pedestrian_m;
      case base::ObjectType::BICYCLE:
        return options_.gate_bicycle_m;
      case base::ObjectType::VEHICLE:
        return options_.gate_vehicle_m;
      default:
        return options_.gate_unknown_m;
    }
  }

  // Strict weak ordering on detection content; index breaks exact ties only.
  static bool DetectionLess(const base::Object &a, const base::Object &b,
                            int ia, int ib) {
    auto k = [](double v) { return std::isfinite(v) ? v : 0.0; };
    const auto ka = std::make_tuple(
        a.center.x(), a.center.y(), k(a.center.z()), static_cast<int>(a.type),
        static_cast<int>(a.sub_type), k(a.size.x()), k(a.size.y()),
        k(a.size.z()), k(a.theta), ia);
    const auto kb = std::make_tuple(
        b.center.x(), b.center.y(), k(b.center.z()), static_cast<int>(b.type),
        static_cast<int>(b.sub_type), k(b.size.x()), k(b.size.y()),
        k(b.size.z()), k(b.theta), ib);
    return ka < kb;
  }

  bool Confirmed(const Track &trk) const {
    return trk.has_velocity && trk.hits >= options_.min_hits_to_confirm &&
           trk.velocity_updates >= options_.min_velocity_updates_to_confirm;
  }

  base::MotionState ObservedMotionState(const Track& track) const {
    constexpr double kMovingSpeedMps = 0.55;
    constexpr double kFastMeasuredSpeedMps = 2.0;
    constexpr double kMinFilteredTrackAgeS = 1.0;
    const bool velocity_confirmed = Confirmed(track);
    const double measured_speed = track.velocity.norm();
    if (velocity_confirmed && measured_speed > kFastMeasuredSpeedMps) {
      return base::MotionState::MOVING;
    }
    if (track.kalman_initialized &&
        track.hits >= options_.min_hits_to_confirm &&
        track.last_seen - track.first_seen >= kMinFilteredTrackAgeS) {
      // The filtered velocity is less sensitive to frame-to-frame box jitter.
      if (track.kalman_state.segment<2>(3).norm() <= kMovingSpeedMps) {
        return base::MotionState::STATIONARY;
      }
      return velocity_confirmed ? base::MotionState::MOVING
                                : base::MotionState::UNKNOWN;
    }
    if (!velocity_confirmed) {
      return base::MotionState::UNKNOWN;
    }
    if (measured_speed > kMovingSpeedMps) {
      return base::MotionState::MOVING;
    }
    return track.last_seen - track.first_seen >= 0.55
               ? base::MotionState::STATIONARY
               : base::MotionState::UNKNOWN;
  }

  const E2EKalmanClassParams &KalmanFor(base::ObjectType type) const {
    switch (type) {
      case base::ObjectType::PEDESTRIAN:
        return options_.kalman_pedestrian;
      case base::ObjectType::BICYCLE:
        return options_.kalman_bicycle;
      case base::ObjectType::VEHICLE:
        return options_.kalman_vehicle;
      default:
        return options_.kalman_unknown;
    }
  }

  struct KalmanPrediction {
    Eigen::Matrix<double, 6, 1> state = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> covariance =
        Eigen::Matrix<double, 6, 6>::Identity();
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  static Eigen::Matrix3d MeasurementNoise(const E2EKalmanClassParams &p) {
    Eigen::Matrix3d r = Eigen::Matrix3d::Zero();
    r(0, 0) = p.measurement_xy_m * p.measurement_xy_m;
    r(1, 1) = r(0, 0);
    r(2, 2) = p.measurement_z_m * p.measurement_z_m;
    return r;
  }

  // Measured center; a non-finite z is replaced with the predicted z so an
  // xy-only detection still gates in xy and leaves z unchanged.
  static Eigen::Vector3d MeasuredCenter(const base::Object &det,
                                        double fallback_z) {
    return Eigen::Vector3d(det.center.x(), det.center.y(),
                           std::isfinite(det.center.z()) ? det.center.z()
                                                         : fallback_z);
  }

  KalmanPrediction PredictKalman(const Track &trk, double timestamp) const {
    KalmanPrediction out;
    out.state = trk.kalman_state;
    out.covariance = trk.kalman_covariance;
    if (!trk.kalman_initialized) {
      return out;
    }
    // Same cap as the legacy prediction; tracks expire at ttl_s anyway.
    const double dt =
        std::min(std::max(timestamp - trk.kalman_time, 0.0), options_.ttl_s);
    if (dt <= options_.time_epsilon_s) {
      return out;
    }
    const auto &params = KalmanFor(trk.type);
    Eigen::Matrix<double, 6, 6> f = Eigen::Matrix<double, 6, 6>::Identity();
    f(0, 3) = dt;
    f(1, 4) = dt;
    f(2, 5) = dt;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    Eigen::Matrix<double, 6, 6> process = Eigen::Matrix<double, 6, 6>::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      const double a =
          axis < 2 ? params.process_accel_mps2 : params.process_accel_z_mps2;
      const double q = a * a;
      process(axis, axis) = 0.25 * dt4 * q;
      process(axis, axis + 3) = 0.5 * dt3 * q;
      process(axis + 3, axis) = 0.5 * dt3 * q;
      process(axis + 3, axis + 3) = dt2 * q;
    }
    out.state = f * out.state;
    out.covariance = f * out.covariance * f.transpose() + process;
    out.covariance = 0.5 * (out.covariance + out.covariance.transpose());
    return out;
  }

  // 3D chi-square gate. On pass, *cost is d^2 + ln|S|: comparable across
  // tracks with different uncertainty, so a long-coasting track with a wide
  // covariance does not outrank a freshly observed one at the same distance.
  bool KalmanGateCost(const Track &trk, const KalmanPrediction &prediction,
                      const base::Object &det, double *cost) const {
    const auto &params = KalmanFor(trk.type);
    const Eigen::Vector3d innovation =
        MeasuredCenter(det, prediction.state(2)) -
        prediction.state.template head<3>();
    const Eigen::Matrix3d s =
        prediction.covariance.template topLeftCorner<3, 3>() +
        MeasurementNoise(params);
    const Eigen::LLT<Eigen::Matrix3d> llt(s);
    if (llt.info() != Eigen::Success || !innovation.allFinite()) {
      return false;
    }
    const Eigen::Vector3d whitened = llt.matrixL().solve(innovation);
    const double d2 = whitened.squaredNorm();
    if (!std::isfinite(d2) || d2 > params.gate_chi2) {
      return false;
    }
    const auto diag = llt.matrixLLT().diagonal();
    const double log_det =
        2.0 * (std::log(diag(0)) + std::log(diag(1)) + std::log(diag(2)));
    *cost = d2 + log_det;
    return std::isfinite(*cost);
  }

  void InitializeKalman(Track *trk, const base::Object &det,
                        double timestamp) const {
    trk->kalman_initialized = false;
    if (!options_.enable_kalman_gate) {
      return;
    }
    const auto &params = KalmanFor(trk->type);
    trk->kalman_state.setZero();
    const bool z_ok = std::isfinite(det.center.z());
    trk->kalman_state.template head<3>() = MeasuredCenter(det, 0.0);
    // Zero initial velocity: VAD's model velocity is not trusted here.
    trk->kalman_covariance.setZero();
    trk->kalman_covariance.template topLeftCorner<3, 3>() =
        MeasurementNoise(params);
    if (!z_ok) {
      trk->kalman_covariance(2, 2) = 100.0;
    }
    const double v2 = params.initial_velocity_mps * params.initial_velocity_mps;
    trk->kalman_covariance(3, 3) = v2;
    trk->kalman_covariance(4, 4) = v2;
    // Vertical motion of road users is small.
    trk->kalman_covariance(5, 5) = 1.0;
    trk->kalman_time = timestamp;
    trk->kalman_initialized = true;
  }

  // Must be called while trk->kalman_time still holds the previous
  // correction time. Same-time frames are skipped: correcting twice with one
  // measurement would shrink the covariance without new information.
  void CorrectKalman(double timestamp, Track *trk,
                     const base::Object &det) const {
    if (!options_.enable_kalman_gate) {
      return;
    }
    if (!trk->kalman_initialized) {
      InitializeKalman(trk, det, timestamp);
      return;
    }
    if (timestamp - trk->kalman_time <= options_.time_epsilon_s) {
      return;
    }
    const auto &params = KalmanFor(trk->type);
    const KalmanPrediction prediction = PredictKalman(*trk, timestamp);
    const Eigen::Matrix3d r = MeasurementNoise(params);
    const Eigen::Vector3d innovation =
        MeasuredCenter(det, prediction.state(2)) -
        prediction.state.template head<3>();
    const Eigen::Matrix3d s =
        prediction.covariance.template topLeftCorner<3, 3>() + r;
    const Eigen::LLT<Eigen::Matrix3d> llt(s);
    if (llt.info() != Eigen::Success) {
      InitializeKalman(trk, det, timestamp);
      return;
    }
    // K = P H^T S^-1, computed as (S^-1 H P)^T since S and P are symmetric.
    const Eigen::Matrix<double, 6, 3> gain =
        llt.solve(prediction.covariance.template topRows<3>()).transpose();
    Eigen::Matrix<double, 3, 6> h = Eigen::Matrix<double, 3, 6>::Zero();
    h.template leftCols<3>().setIdentity();
    const Eigen::Matrix<double, 6, 6> i_kh =
        Eigen::Matrix<double, 6, 6>::Identity() - gain * h;
    // Joseph form keeps the covariance symmetric positive semi-definite.
    Eigen::Matrix<double, 6, 6> p = i_kh * prediction.covariance *
                                        i_kh.transpose() +
                                    gain * r * gain.transpose();
    p = 0.5 * (p + p.transpose());
    trk->kalman_state = prediction.state + gain * innovation;
    trk->kalman_covariance = p;
    trk->kalman_time = timestamp;
    if (!trk->kalman_state.allFinite() ||
        !trk->kalman_covariance.allFinite() ||
        (trk->kalman_covariance.diagonal().array() <= 0.0).any()) {
      InitializeKalman(trk, det, timestamp);
    }
  }

  void DropVelocity(Track *trk) const {
    trk->has_velocity = false;
    trk->velocity_updates = 0;
    trk->velocity.setZero();
  }

  void UpdateTrack(double timestamp, Track *trk, base::Object *det) {
    const Eigen::Vector2d c = Center2d(*det);
    const double dt = timestamp - trk->last_seen;
    if (dt > options_.time_epsilon_s) {
      ++trk->hits;
      // Sample velocity against the reference point once enough time has
      // passed. A too-long interval drops the estimate and restarts the
      // reference, so a stale velocity is never carried across it.
      const double ref_dt = timestamp - trk->ref_time;
      if (ref_dt > options_.max_velocity_dt_s) {
        DropVelocity(trk);
        trk->ref_center = c;
        trk->ref_time = timestamp;
      } else if (ref_dt >= options_.min_velocity_dt_s) {
        const Eigen::Vector2d v = (c - trk->ref_center) / ref_dt;
        trk->ref_center = c;
        trk->ref_time = timestamp;
        if (!v.allFinite() || v.norm() > options_.max_speed_mps) {
          DropVelocity(trk);
        } else if (!trk->has_velocity) {
          trk->velocity = v;
          trk->has_velocity = true;
          trk->velocity_updates = 1;
        } else if ((v - trk->velocity).norm() >
                   options_.max_velocity_innovation_mps) {
          DropVelocity(trk);
        } else {
          trk->velocity = (1.0 - options_.velocity_alpha) * trk->velocity +
                          options_.velocity_alpha * v;
          ++trk->velocity_updates;
        }
      }
      // Keep the previous last_seen through Kalman correction so PredictKalman
      // propagates the state to this measurement timestamp.
    }
    // Same-time (duplicate) frames refresh the observation only: no hit, no
    // velocity sample, no change to last_seen.
    trk->center = c;
    trk->type = det->type;
    CorrectKalman(timestamp, trk, *det);
    if (dt > options_.time_epsilon_s) {
      trk->last_seen = timestamp;
    }
    WriteOutputs(timestamp, *trk, det);
    CopyObserved(*det, trk);
  }

  void WriteOutputs(double timestamp, const Track &trk, base::Object *det) {
    det->track_id = trk.id;
    det->tracking_time = std::max(timestamp - trk.first_seen, 0.0);
    det->latest_tracked_time = timestamp;
    det->motion_state = ObservedMotionState(trk);
    if (options_.override_velocity_when_confirmed && Confirmed(trk)) {
      det->velocity.x() = static_cast<float>(trk.velocity.x());
      det->velocity.y() = static_cast<float>(trk.velocity.y());
      ++stats_.velocity_overrides;
    }
  }

  void ExpireTracks(double timestamp, const base::Object* blocker) {
    // Keep associating the current blocker across a longer detection gap.
    // AppendCoasted still uses the normal publication and bypass limits.
    constexpr double kBlockingTrackAssociationTtlS = 2.5;
    constexpr double kBlockingPedestrianAssociationTtlS = 10.0;
    const size_t before = tracks_.size();
    const auto expired =
        std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track& track) {
          double ttl = options_.ttl_s;
          if (blocker && track.id == blocker->track_id) {
            ttl = std::max(ttl, blocker->type == base::ObjectType::PEDESTRIAN
                                    ? kBlockingPedestrianAssociationTtlS
                                    : kBlockingTrackAssociationTtlS);
          }
          return timestamp - track.last_seen > ttl + options_.time_epsilon_s;
        });
    tracks_.erase(expired, tracks_.end());
    stats_.expired += static_cast<int>(before - tracks_.size());
  }

  bool IdInUse(int id) const {
    for (const Track &trk : tracks_) {
      if (trk.id == id) {
        return true;
      }
    }
    return false;
  }

  // Monotonic across resets; wraps to 0 only after INT_MAX and skips IDs of
  // live tracks.
  int NextId() {
    for (;;) {
      const int id = next_id_;
      next_id_ =
          (next_id_ == std::numeric_limits<int>::max()) ? 0 : next_id_ + 1;
      if (!IdInUse(id)) {
        return id;
      }
    }
  }

  void ClearTracks() {
    tracks_.clear();
    has_last_timestamp_ = false;
    last_timestamp_ = 0.0;
  }

  E2EObjectTrackerOptions options_;
  std::vector<Track, Eigen::aligned_allocator<Track>> tracks_;
  int next_id_ = 0;
  int reset_count_ = 0;
  bool has_last_timestamp_ = false;
  double last_timestamp_ = 0.0;
  E2EObjectTrackerStats stats_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
