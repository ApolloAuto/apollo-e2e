/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#include "modules/e2e/planners/flowad/decoder/flowad_decoder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
#include <vector>

#include "cyber/common/log.h"
#include "modules/e2e/planners/flowad/inference/flowad_spec.h"
#include "modules/perception/common/base/blob.h"
#include "modules/perception/common/base/object.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

using BlobPtr = std::shared_ptr<base::Blob<float>>;

float Sigmoid(float x) {
  if (x >= 0.0f) {
    const float e = std::exp(-x);
    return 1.0f / (1.0f + e);
  }
  const float e = std::exp(x);
  return e / (1.0f + e);
}

// FlowAD/SparseDrive uses x-right, y-forward; Apollo lidar uses
// x-forward, y-left.
void ModelToApollo(double model_x, double model_y, double* apollo_x,
                   double* apollo_y) {
  if (apollo_x) *apollo_x = model_y;
  if (apollo_y) *apollo_y = -model_x;
}

void ModelVelocityToApollo(float model_vx, float model_vy, float* apollo_vx,
                           float* apollo_vy) {
  if (apollo_vx) *apollo_vx = model_vy;
  if (apollo_vy) *apollo_vy = -model_vx;
}

float SafeExp(float value) {
  if (!std::isfinite(value)) {
    return 0.0f;
  }
  return std::min(200.0f, std::exp(std::min(value, 20.0f)));
}

double NormalizeAngle(double value) {
  while (value > M_PI) value -= 2.0 * M_PI;
  while (value < -M_PI) value += 2.0 * M_PI;
  return value;
}

void AppendTrajectoryPoint(apollo::common::Trajectory* trajectory, double x,
                           double y, double relative_time) {
  auto* point = trajectory->add_trajectory_point();
  point->mutable_path_point()->set_x(x);
  point->mutable_path_point()->set_y(y);
  point->set_relative_time(relative_time);
}

}  // namespace

void FlowADDecoder::Init(const std::vector<base::ObjectSubType>& types,
                         float score_threshold) {
  types_ = types;
  score_threshold_ = score_threshold;
  const char* dump_path = std::getenv("APOLLO_FLOWAD_DECODE_DUMP");
  decode_dump_path_ = dump_path == nullptr ? "" : dump_path;
}

bool FlowADDecoder::Decode(InferenceEngine* engine, TurnType command,
                           bool state_reset, E2EPlanOutput* output) {
  if (engine == nullptr || output == nullptr) {
    return false;
  }
  if (!DecodeObjects(engine, output) ||
      !DecodePlan(engine, command, output)) {
    return false;
  }
  // Periodic sanity line: enough to tell "runs and decodes" from "runs and
  // publishes garbage" without dumping 900 queries per frame.
  if (decoded_frames_++ % 30 == 0) {
    float best = 0.0f;
    for (const auto& object : output->objects) {
      best = std::max(best, object->confidence);
    }
    const int point_count = output->ego_plan.trajectory_point_size();
    double plan_len = 0.0;
    if (point_count >= 2) {
      const auto& first = output->ego_plan.trajectory_point(0).path_point();
      const auto& last =
          output->ego_plan.trajectory_point(point_count - 1).path_point();
      plan_len = std::hypot(last.x() - first.x(), last.y() - first.y());
    }
    AINFO << "[FLOWAD] frame=" << decoded_frames_ << " objects="
          << output->objects.size() << " best_conf=" << best << " cmd="
          << static_cast<int>(command) << " plan_points=" << point_count
          << " plan_len_m=" << plan_len
          << " proposals=" << last_finite_boxes_
          << " class_pass=" << last_class_pass_
          << " fused_pass=" << last_fused_pass_ << " score_bins="
          << last_score_bins_[0] << "/" << last_score_bins_[1] << "/"
          << last_score_bins_[2] << "/" << last_score_bins_[3] << "/"
          << last_score_bins_[4] << "/" << last_score_bins_[5]
          << " class_counts=" << last_class_counts_[0] << ","
          << last_class_counts_[1] << "," << last_class_counts_[2] << ","
          << last_class_counts_[3] << "," << last_class_counts_[4] << ","
          << last_class_counts_[5] << "," << last_class_counts_[6] << ","
          << last_class_counts_[7] << "," << last_class_counts_[8] << ","
          << last_class_counts_[9]
          << (state_reset ? " (state reset)" : "");
  }
  return true;
}

bool FlowADDecoder::DecodeObjects(InferenceEngine* engine,
                                  E2EPlanOutput* output) {
  const BlobPtr det_cls = engine->Blob("det_cls");
  const BlobPtr det_reg = engine->Blob("det_reg");
  const BlobPtr det_quality = engine->Blob("det_quality");
  const BlobPtr motion_cls = engine->Blob("motion_cls");
  const BlobPtr motion_reg = engine->Blob("motion_reg");
  if (!det_cls || !det_reg || !det_quality || !motion_cls || !motion_reg) {
    AERROR << "FlowAD: detection output blob is missing";
    return false;
  }
  const float* cls = det_cls->cpu_data();
  const float* reg = det_reg->cpu_data();
  const float* quality = det_quality->cpu_data();
  const float* motion_scores = motion_cls->cpu_data();
  const float* motion = motion_reg->cpu_data();
  struct Candidate {
    int query;
    int label;
    float score;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(flowad::kNumQueries);
  last_score_bins_.fill(0);
  last_class_score_bins_.fill(0);
  last_class_counts_.fill(0);
  last_finite_boxes_ = 0;
  last_class_pass_ = 0;
  last_fused_pass_ = 0;
  auto score_bin = [](float value) {
    const std::array<float, 5> edges = {0.05f, 0.1f, 0.2f, 0.3f, 0.5f};
    return std::upper_bound(edges.begin(), edges.end(), value) - edges.begin();
  };
  std::ofstream dump;
  if (!decode_dump_path_.empty()) {
    dump.open(decode_dump_path_, std::ios::app);
    if (!dump) {
      AERROR << "FlowAD: cannot open decode dump " << decode_dump_path_;
    } else {
      // An epoch timestamp has ten integer digits; precision 9 would print
      // 1.72672905e+09 and silently round frames to the nearest 10 s.
      dump << std::setprecision(17) << "{\"frame\":" << decoded_frames_
           << ",\"ts\":" << diagnostic_timestamp_
           << std::setprecision(9) << ",\"threshold\":" << score_threshold_
           << ",\"queries\":[";
    }
  }
  bool first_dump = true;
  for (int q = 0; q < flowad::kNumQueries; ++q) {
    int label = 0;
    float best_logit = cls[q * flowad::kNumClasses];
    for (int c = 1; c < flowad::kNumClasses; ++c) {
      if (cls[q * flowad::kNumClasses + c] > best_logit) {
        best_logit = cls[q * flowad::kNumClasses + c];
        label = c;
      }
    }
    const float class_score = Sigmoid(best_logit);
    const float quality_score = Sigmoid(quality[q * 2]);
    const float score = class_score * quality_score;
    const float* box = reg + q * 11;
    const bool finite_box = std::all_of(box, box + 11, [](float value) {
      return std::isfinite(value);
    });
    if (std::isfinite(score) && finite_box) {
      ++last_finite_boxes_;
      ++last_class_score_bins_[score_bin(class_score)];
      ++last_score_bins_[score_bin(score)];
      last_class_pass_ += class_score >= score_threshold_;
      last_fused_pass_ += score >= score_threshold_;
      if (dump.is_open() && class_score >= 0.05f) {
        if (!first_dump) dump << ',';
        first_dump = false;
        dump << "{\"q\":" << q << ",\"label\":" << label
             << ",\"cls\":" << class_score << ",\"quality\":" << quality_score
             << ",\"score\":" << score << ",\"box\":[";
        for (int j = 0; j < 11; ++j) {
          if (j != 0) dump << ',';
          dump << box[j];
        }
        dump << "]}";
      }
    }
    // SparseBox3DDecoder masks the class probability BEFORE multiplying by
    // centerness. Quality changes ranking/confidence, not the class gate.
    // Keep fused confidence on Object so the separate safety threshold is
    // not weakened when class-qualified, lower-quality boxes are published.
    if (!std::isfinite(score) || class_score < score_threshold_) {
      continue;
    }
    if (!std::isfinite(box[0]) || !std::isfinite(box[1]) ||
        !std::isfinite(box[2])) {
      continue;
    }
    ++last_class_counts_[label];
    candidates.push_back({q, label, score});
  }
  if (dump.is_open()) {
    dump << "],\"finite\":" << last_finite_boxes_
         << ",\"class_pass\":" << last_class_pass_
         << ",\"fused_pass\":" << last_fused_pass_ << ",\"class_bins\":[";
    for (size_t i = 0; i < last_class_score_bins_.size(); ++i) {
      if (i != 0) dump << ',';
      dump << last_class_score_bins_[i];
    }
    dump << "],\"fused_bins\":[";
    for (size_t i = 0; i < last_score_bins_.size(); ++i) {
      if (i != 0) dump << ',';
      dump << last_score_bins_[i];
    }
    dump << "]}\n";
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.score != b.score) return a.score > b.score;
              if (a.label != b.label) return a.label < b.label;
              return a.query < b.query;
            });
  if (candidates.size() > 300) candidates.resize(300);

  output->objects.clear();
  for (const Candidate& candidate : candidates) {
    const int q = candidate.query;
    const float* box = reg + q * 11;
    const base::ObjectSubType subtype =
        candidate.label >= 0 &&
                candidate.label < static_cast<int>(types_.size())
            ? types_[candidate.label]
            : base::ObjectSubType::UNKNOWN;
    base::ObjectPtr object(new base::Object());
    object->sub_type = subtype;
    object->type = base::kSubType2TypeMap.at(subtype);
    object->confidence = candidate.score;
    object->type_probs.assign(
        static_cast<int>(base::ObjectType::MAX_OBJECT_TYPE), 0.0f);
    object->sub_type_probs.assign(
        static_cast<int>(base::ObjectSubType::MAX_OBJECT_TYPE), 0.0f);
    object->type_probs[static_cast<int>(object->type)] = candidate.score;
    object->sub_type_probs[static_cast<int>(subtype)] = candidate.score;
    double ax = 0.0;
    double ay = 0.0;
    ModelToApollo(box[0], box[1], &ax, &ay);
    object->camera_supplement.local_center =
        Eigen::Vector3f(static_cast<float>(ax), static_cast<float>(ay), box[2]);
    object->center = object->camera_supplement.local_center.cast<double>();
    object->size[0] = SafeExp(box[3]);
    object->size[1] = SafeExp(box[4]);
    object->size[2] = SafeExp(box[5]);
    object->theta = static_cast<float>(
        NormalizeAngle(std::atan2(box[6], box[7]) - M_PI * 0.5));
    object->direction = Eigen::Vector3f(std::cos(object->theta),
                                        std::sin(object->theta), 0.0f);
    ModelVelocityToApollo(box[8], box[9], &object->velocity.x(),
                          &object->velocity.y());
    object->velocity.z() = box[10];

    int best_mode = 0;
    float best_mode_score = motion_scores[q * flowad::kMotionModes];
    for (int mode = 1; mode < flowad::kMotionModes; ++mode) {
      if (motion_scores[q * flowad::kMotionModes + mode] > best_mode_score) {
        best_mode_score = motion_scores[q * flowad::kMotionModes + mode];
        best_mode = mode;
      }
    }
    std::array<Eigen::Vector2d, flowad::kMotionSteps + 1> future;
    future[0] = Eigen::Vector2d(box[0], box[1]);
    double mx = box[0];
    double my = box[1];
    for (int step = 0; step < flowad::kMotionSteps; ++step) {
      const size_t index =
          (static_cast<size_t>(q) * flowad::kMotionModes + best_mode) *
              flowad::kMotionSteps * 2 +
          static_cast<size_t>(step) * 2;
      mx += motion[index];
      my += motion[index + 1];
      future[step + 1] = Eigen::Vector2d(mx, my);
    }
    for (int i = 0; i < flowad::kAgentFuturePoints; ++i) {
      const double t = i * flowad::kAgentFutureDtS;
      const double u = t / 0.5;
      const int left = std::min(
          flowad::kMotionSteps - 1,
          std::max(0, static_cast<int>(std::floor(u))));
      const double alpha = std::min(1.0, std::max(0.0, u - left));
      const Eigen::Vector2d point =
          future[left] * (1.0 - alpha) + future[left + 1] * alpha;
      ModelToApollo(point.x(), point.y(), &object->drops[i].x(),
                    &object->drops[i].y());
      object->drops[i].z() = box[2];
    }
    output->objects.push_back(object);
  }
  return true;
}

bool FlowADDecoder::DecodePlan(InferenceEngine* engine, TurnType command,
                               E2EPlanOutput* output) const {
  const BlobPtr plan_cls = engine->Blob("plan_cls");
  const BlobPtr plan_reg = engine->Blob("plan_reg");
  if (!plan_cls || !plan_reg) {
    AERROR << "FlowAD: plan output blob is missing";
    return false;
  }
  const float* scores = plan_cls->cpu_data();
  const float* regressions = plan_reg->cpu_data();
  int flow_command = 2;  // FlowAD labels: right=0, left=1, straight=2.
  if (command == TurnType::TURN_RIGHT) flow_command = 0;
  if (command == TurnType::TURN_LEFT) flow_command = 1;
  int mode = 0;
  float best = scores[flow_command * flowad::kNumPlanModes];
  for (int candidate = 1; candidate < flowad::kNumPlanModes; ++candidate) {
    if (scores[flow_command * flowad::kNumPlanModes + candidate] > best) {
      best = scores[flow_command * flowad::kNumPlanModes + candidate];
      mode = candidate;
    }
  }
  output->ego_plan.clear_trajectory_point();
  double mx = 0.0;
  double my = 0.0;
  for (int step = 0; step < flowad::kPlanSteps; ++step) {
    const size_t index =
        (static_cast<size_t>(flow_command) * flowad::kNumPlanModes + mode) *
            flowad::kPlanSteps * 2 +
        static_cast<size_t>(step) * 2;
    mx += regressions[index];
    my += regressions[index + 1];
    double ax = 0.0;
    double ay = 0.0;
    ModelToApollo(mx, my, &ax, &ay);
    AppendTrajectoryPoint(&output->ego_plan, ax, ay,
                          flowad::kPlanStepSeconds * (step + 1));
  }
  return output->ego_plan.trajectory_point_size() >= 2;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
