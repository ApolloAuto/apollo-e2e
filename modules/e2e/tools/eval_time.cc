// Time-domain evaluation of published plans against the driven path, plus
// frame-to-frame consistency.
// Usage: eval_time <source_record> <plan_record...>
//
// For each moving plan frame (header time t0) and horizon h in {0.5,1,2,3} s:
//   - take the plan point whose relative_time is h (interpolated)
//   - take the localization pose at t0 + h (interpolated)
//   - report longitudinal error (along driven heading at t0+h), lateral
//     error, and speed error (plan v - measured speed).
// Consistency: for consecutive plans k-1, k, compare the positions both plans
// predict for the same absolute time t0_k + h.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <vector>

#include "cyber/record/record_reader.h"
#include "modules/common_msgs/localization_msgs/localization.pb.h"
#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/common_msgs/perception_msgs/perception_obstacle.pb.h"

namespace {

struct Loc {
  double t, x, y, h, v;
};

struct Pt {
  double t, x, y, v, heading, a;
};

bool LocAt(const std::vector<Loc>& locs, double t, Loc* out) {
  if (locs.empty() || t < locs.front().t || t > locs.back().t) return false;
  auto it = std::lower_bound(locs.begin(), locs.end(), t,
                             [](const Loc& l, double v) { return l.t < v; });
  if (it == locs.begin()) {
    *out = *it;
    return true;
  }
  const Loc& b = *it;
  const Loc& a = *(it - 1);
  if (b.t - a.t > 0.2) return false;
  const double u = (t - a.t) / std::max(1e-6, b.t - a.t);
  out->t = t;
  out->x = a.x + u * (b.x - a.x);
  out->y = a.y + u * (b.y - a.y);
  out->h = a.h + u * std::remainder(b.h - a.h, 2.0 * M_PI);
  out->v = a.v + u * (b.v - a.v);
  return true;
}

bool PlanAt(const std::vector<Pt>& p, double t, Pt* out) {
  if (p.size() < 2 || t < p.front().t || t > p.back().t + 1e-6) return false;
  for (size_t i = 1; i < p.size(); ++i) {
    if (p[i].t + 1e-9 >= t) {
      const double u = (t - p[i - 1].t) / std::max(1e-6, p[i].t - p[i - 1].t);
      out->t = t;
      out->x = p[i - 1].x + u * (p[i].x - p[i - 1].x);
      out->y = p[i - 1].y + u * (p[i].y - p[i - 1].y);
      out->v = p[i - 1].v + u * (p[i].v - p[i - 1].v);
      out->heading = p[i - 1].heading + u *
          std::remainder(p[i].heading - p[i - 1].heading, 2.0 * M_PI);
      out->a = p[i - 1].a + u * (p[i].a - p[i - 1].a);
      return true;
    }
  }
  return false;
}

struct Stat {
  std::vector<double> v;
  void Add(double x) { v.push_back(x); }
  void Print(const char* name) const {
    if (v.empty()) {
      std::printf("  %-22s n=0\n", name);
      return;
    }
    std::vector<double> a(v);
    std::vector<double> ab(v.size());
    std::transform(v.begin(), v.end(), ab.begin(),
                   [](double x) { return std::fabs(x); });
    std::sort(a.begin(), a.end());
    std::sort(ab.begin(), ab.end());
    const double mean =
        std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
    const double mabs = std::accumulate(ab.begin(), ab.end(), 0.0) /
                        static_cast<double>(ab.size());
    std::printf("  %-22s n=%-4zu mean=%+.3f |mean|=%.3f p50|=%.3f p95|=%.3f max|=%.3f\n",
                name, v.size(), mean, mabs, ab[ab.size() / 2],
                ab[ab.size() * 95 / 100], ab.back());
  }
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <source_record> <plan_record...>\n", argv[0]);
    return 1;
  }
  std::vector<Loc> locs;
  {
    apollo::cyber::record::RecordReader reader(argv[1]);
    if (!reader.IsValid()) return 1;
    apollo::cyber::record::RecordMessage msg;
    while (reader.ReadMessage(&msg)) {
      if (msg.channel_name != "/apollo/localization/pose") continue;
      apollo::localization::LocalizationEstimate loc;
      if (!loc.ParseFromString(msg.content) || !loc.has_pose()) continue;
      const auto& p = loc.pose();
      locs.push_back({loc.header().timestamp_sec(), p.position().x(),
                      p.position().y(), p.heading(),
                      std::hypot(p.linear_velocity().x(), p.linear_velocity().y())});
    }
  }
  std::sort(locs.begin(), locs.end(),
            [](const Loc& a, const Loc& b) { return a.t < b.t; });
  if (locs.empty()) {
    std::fprintf(stderr, "no localization samples in source record\n");
    return 1;
  }

  std::map<double, std::vector<Pt>> plans;  // ordered by t0
  std::map<double, apollo::perception::PerceptionObstacles> perceptions;
  for (int a = 2; a < argc; ++a) {
    apollo::cyber::record::RecordReader reader(argv[a]);
    if (!reader.IsValid()) continue;
    apollo::cyber::record::RecordMessage msg;
    while (reader.ReadMessage(&msg)) {
      if (msg.channel_name == "/apollo/perception/obstacles") {
        apollo::perception::PerceptionObstacles obs;
        if (obs.ParseFromString(msg.content)) {
          const double t = obs.header().camera_timestamp() * 1e-9;
          if (t >= locs.front().t && t <= locs.back().t) perceptions[t] = obs;
        }
      }
      if (msg.channel_name != "/apollo/planning") continue;
      apollo::planning::ADCTrajectory traj;
      if (!traj.ParseFromString(msg.content)) continue;
      const double t0 = traj.header().timestamp_sec();
      if (t0 < locs.front().t || t0 > locs.back().t) continue;
      std::vector<Pt> pts;
      bool valid = true;
      for (const auto& tp : traj.trajectory_point()) {
        const double t = tp.relative_time(), x = tp.path_point().x(),
                     y = tp.path_point().y(), v = tp.v();
        if (!std::isfinite(t) || !std::isfinite(x) || !std::isfinite(y) ||
            !std::isfinite(v) || (!pts.empty() && t <= pts.back().t)) {
          valid = false;
          break;
        }
        pts.push_back({t, x, y, v, tp.path_point().theta(), tp.a()});
      }
      if (valid && pts.size() >= 2) plans[t0] = pts;
    }
  }

  Stat object_count, object_age, object_speed;
  std::set<int> unique_ids;
  int duplicate_ids = 0, nonfinite_objects = 0, obs_total = 0, aged_objects = 0;
  for (const auto& frame : perceptions) {
    std::set<int> frame_ids;
    object_count.Add(frame.second.perception_obstacle_size());
    for (const auto& obj : frame.second.perception_obstacle()) {
      ++obs_total;
      if (!frame_ids.insert(obj.id()).second) ++duplicate_ids;
      unique_ids.insert(obj.id());
      const double speed = std::hypot(obj.velocity().x(), obj.velocity().y());
      if (!std::isfinite(obj.position().x()) || !std::isfinite(obj.position().y()) ||
          !std::isfinite(speed)) ++nonfinite_objects;
      object_age.Add(obj.tracking_time());
      if (obj.tracking_time() > 0.0) ++aged_objects;
      if (std::isfinite(speed)) object_speed.Add(speed);
    }
  }
  std::printf("perception frames %zu, detections %d, unique IDs %zu, aged detections %d, duplicate IDs/frame %d, nonfinite %d\n",
      perceptions.size(), obs_total, unique_ids.size(), aged_objects,
      duplicate_ids, nonfinite_objects);
  object_count.Print("objects_per_frame");
  object_age.Print("object_track_age_s");
  object_speed.Print("object_speed_mps");

  const double horizons[] = {0.5, 1.0, 2.0, 2.9};
  std::map<double, Stat> lon, lat, dv, cons, cons_lat, cons_heading;
  Stat v0err, v0nonstop, accel, jerk, spacing, frame_dt;
  int holds = 0, gaps = 0;
  double last_frame = 0.0;
  int frames = 0;
  int moving = 0;
  const std::vector<Pt>* prev = nullptr;
  double prev_t0 = 0.0;
  for (const auto& kv : plans) {
    const double t0 = kv.first;
    const auto& p = kv.second;
    ++frames;
    if (last_frame > 0.0 && t0 > last_frame) {
      frame_dt.Add(t0 - last_frame);
      if (t0 - last_frame > 0.15) ++gaps;
    }
    last_frame = t0;
    bool hold = true;
    for (size_t i = 1; i < p.size(); ++i) {
      const double dt = p[i].t - p[i - 1].t;
      const double a = (p[i].v - p[i - 1].v) / dt;
      accel.Add(a);
      jerk.Add((p[i].a - p[i - 1].a) / dt);
      spacing.Add(std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y) -
                  0.5 * (p[i].v + p[i - 1].v) * dt);
      if (p[i].v > 1e-3) hold = false;
    }
    if (hold && p.front().v <= 1e-3) ++holds;
    Loc l0;
    if (!LocAt(locs, t0, &l0)) continue;
    // Only score frames where the vehicle moves forward over the horizon;
    // standing and reverse frames are hold-stops by design.
    Loc l_end;
    if (!LocAt(locs, t0 + 2.9, &l_end)) continue;
    const double fwd = (l_end.x - l0.x) * std::cos(l0.h) + (l_end.y - l0.y) * std::sin(l0.h);
    if (fwd < 0.5) {
      prev = nullptr;
      continue;
    }
    ++moving;
    v0err.Add(p.front().v - l0.v);
    if (!hold) v0nonstop.Add(p.front().v - l0.v);
    for (double h : horizons) {
      Pt pp;
      Loc lh;
      if (!PlanAt(p, h, &pp) || !LocAt(locs, t0 + h, &lh)) continue;
      const double dx = pp.x - lh.x;
      const double dy = pp.y - lh.y;
      lon[h].Add(dx * std::cos(lh.h) + dy * std::sin(lh.h));
      lat[h].Add(-dx * std::sin(lh.h) + dy * std::cos(lh.h));
      dv[h].Add(pp.v - lh.v);
      if (prev != nullptr && t0 - prev_t0 < 0.25) {
        Pt q;
        if (PlanAt(*prev, t0 - prev_t0 + h, &q)) {
          cons[h].Add(std::hypot(pp.x - q.x, pp.y - q.y));
          cons_lat[h].Add(-(pp.x - q.x) * std::sin(l0.h) +
                          (pp.y - q.y) * std::cos(l0.h));
          cons_heading[h].Add(std::remainder(pp.heading - q.heading,
                                             2.0 * M_PI));
        }
      }
    }
    prev = &p;
    prev_t0 = t0;
  }
  std::printf("plan frames %d, scored (moving forward) %d\n", frames, moving);
  std::printf("zero-speed plans %d; frame gaps >0.15s: %d (sensor-time, not wall-time latency)\n", holds, gaps);
  frame_dt.Print("frame_dt_s");
  accel.Print("actual_accel_mps2");
  jerk.Print("actual_jerk_mps3");
  spacing.Print("spacing_err_m");
  v0err.Print("v0_err_mps");
  v0nonstop.Print("v0_nonstop_err_mps");
  for (double h : horizons) {
    char buf[64];
    std::printf(" horizon %.1f s\n", h);
    std::snprintf(buf, sizeof(buf), "lon_err_m");
    lon[h].Print(buf);
    std::snprintf(buf, sizeof(buf), "lat_err_m");
    lat[h].Print(buf);
    std::snprintf(buf, sizeof(buf), "v_err_mps");
    dv[h].Print(buf);
    std::snprintf(buf, sizeof(buf), "frame_to_frame_m");
    cons[h].Print(buf);
    cons_lat[h].Print("frame_to_frame_lat_m");
    cons_heading[h].Print("frame_to_frame_head_rad");
  }
  if (plans.empty()) {
    std::fprintf(stderr, "no matching valid plans (check sensor timestamp ranges)\n");
    return 1;
  }
  return 0;
}
