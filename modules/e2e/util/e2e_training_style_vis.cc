/******************************************************************************
 * Copyright 2025 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the License);
 *****************************************************************************/
#include "modules/e2e/util/e2e_training_style_vis.h"

#include <cerrno>
#include <cstring>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "modules/perception/common/camera/common/data_provider.h"
#include "modules/e2e/util/e2e_util.h"

#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

namespace apollo {
namespace perception {
namespace camera {

namespace {

constexpr float kAgentConfThre = 0.3f;
constexpr float kMapConfThr = 0.5f;
constexpr int kBevSize = 800;
constexpr float kBevMin = -30.f;
constexpr float kBevMax = 30.f;
// For map pts normalization [0,1] -> metric (Apollo lidar frame) denorm.
constexpr float kMapXMin = -15.f;
constexpr float kMapXMax = 15.f;
constexpr float kMapYMin = -30.f;
constexpr float kMapYMax = 30.f;

static float SafeSigmoid(float x) {
  if (!std::isfinite(x)) {
    return 0.0f;
  }
  if (x >= 0.0f) {
    const float z = std::exp(-x);
    return 1.0f / (1.0f + z);
  }
  const float z = std::exp(x);
  return z / (1.0f + z);
}

static cv::Point2f BevToPix(float x, float y) {
  float u = (x - kBevMin) / (kBevMax - kBevMin) * (kBevSize - 1);
  float v = (kBevMax - y) / (kBevMax - kBevMin) * (kBevSize - 1);
  return cv::Point2f(u, v);
}

static void ComputeBoxCorners(float cx, float cy, float cz, float l, float w,
                              float h, float yaw,
                              std::array<Eigen::Vector3f, 8>* corners) {
  const float hl = l * 0.5f;
  const float hw = w * 0.5f;
  const float hh = h * 0.5f;
  const float c = std::cos(yaw);
  const float s = std::sin(yaw);
  const float body[8][3] = {
      {hl, hw, -hh},   {hl, -hw, -hh},  {-hl, -hw, -hh}, {-hl, hw, -hh},
      {hl, hw, hh},    {hl, -hw, hh},   {-hl, -hw, hh},  {-hl, hw, hh}};
  for (int i = 0; i < 8; ++i) {
    float bx = body[i][0];
    float by = body[i][1];
    float bz = body[i][2];
    float x = c * bx - s * by + cx;
    float y = s * bx + c * by + cy;
    float z = bz + cz;
    (*corners)[i] = Eigen::Vector3f(x, y, z);
  }
}

static bool ProjectPt(const Eigen::Vector3f& p, const float* L, float* u,
                      float* v) {
  float x = p[0], y = p[1], z = p[2];
  float X = L[0] * x + L[1] * y + L[2] * z + L[3];
  float Y = L[4] * x + L[5] * y + L[6] * z + L[7];
  float Z = L[8] * x + L[9] * y + L[10] * z + L[11];
  if (Z <= 1e-3f) {
    return false;
  }
  *u = X / Z;
  *v = Y / Z;
  return true;
}

// Apollo deploy / data_provider order (ONNX image dim): 0 front, 1 right_front,
// 2 left_front, 3 rear, 4 left_rear, 5 right_rear. Merge layout: top =
// [LF, FRONT, RF] = deploy slots [2,0,1]; bottom = [LR, REAR, RR] = [4,3,5].

static cv::Scalar MapColorBgr(int label) {
  // matplotlib names -> rough BGR
  switch (label) {
    case 0:
      return cv::Scalar(235, 140, 100);   // cornflowerblue
    case 1:
      return cv::Scalar(180, 70, 40);    // royalblue
    default:
      return cv::Scalar(128, 128, 128);  // slategrey
  }
}

static void DrawEgoCarBgr(cv::Mat* bev) {
  auto L = [&](float x, float y) {
    cv::Point2f p = BevToPix(x, y);
    return cv::Point(cvRound(p.x), cvRound(p.y));
  };
  cv::line(*bev, L(-0.8f, -1.8f), L(-0.8f, 1.8f),
           cv::Scalar(60, 152, 102), 1, cv::LINE_AA);
  cv::line(*bev, L(-0.8f, 1.8f), L(0.8f, 1.8f), cv::Scalar(60, 152, 102), 1,
           cv::LINE_AA);
  cv::line(*bev, L(0.8f, 1.8f), L(0.8f, -1.8f), cv::Scalar(60, 152, 102), 1,
           cv::LINE_AA);
  cv::line(*bev, L(0.8f, -1.8f), L(-0.8f, -1.8f), cv::Scalar(60, 152, 102), 1,
           cv::LINE_AA);
  cv::line(*bev, L(0.f, 0.f), L(0.f, 1.8f), cv::Scalar(60, 152, 102), 1,
           cv::LINE_AA);
}

static void HsvToBgr(float h, float s, float v, cv::Scalar* bgr) {
  int hi = static_cast<int>(h / 60.f) % 6;
  float f = h / 60.f - hi;
  float p = v * (1 - s);
  float q = v * (1 - f * s);
  float t = v * (1 - (1 - f) * s);
  float r = 0, g = 0, b = 0;
  switch (hi) {
    case 0:
      r = v;
      g = t;
      b = p;
      break;
    case 1:
      r = q;
      g = v;
      b = p;
      break;
    case 2:
      r = p;
      g = v;
      b = t;
      break;
    case 3:
      r = p;
      g = q;
      b = v;
      break;
    case 4:
      r = t;
      g = p;
      b = v;
      break;
    case 5:
      r = v;
      g = p;
      b = q;
      break;
    default:
      break;
  }
  *bgr = cv::Scalar(b * 255, g * 255, r * 255);
}

static void DrawPolylineGradientBgr(cv::Mat* img,
                                    const std::vector<cv::Point2f>& pts,
                                    float h0, float h1) {
  if (pts.size() < 2) {
    return;
  }
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    float a = static_cast<float>(i) / static_cast<float>(pts.size() - 1);
    float h = h0 + (h1 - h0) * a;
    cv::Scalar col;
    HsvToBgr(h, 0.85f, 0.95f, &col);
    cv::line(*img, pts[i], pts[i + 1], col, 2, cv::LINE_AA);
  }
}

static void BuildEgoSegments(const apollo::common::Trajectory& ego,
                             bool cumulative,
                             std::vector<std::pair<cv::Point2f, cv::Point2f>>*
                                 segments_bev) {
  segments_bev->clear();
  const int n = ego.trajectory_point_size();
  if (n < 1) {
    return;
  }
  std::vector<float> xs;
  std::vector<float> ys;
  xs.reserve(n);
  ys.reserve(n);
  for (int i = 0; i < n; ++i) {
    xs.push_back(ego.trajectory_point(i).path_point().x());
    ys.push_back(ego.trajectory_point(i).path_point().y());
  }
  if (cumulative) {
    for (size_t i = 0; i < xs.size(); ++i) {
      if (std::fabs(xs[i]) < 0.01f) {
        xs[i] = 0.f;
      }
      if (std::fabs(ys[i]) < 0.01f) {
        ys[i] = 0.f;
      }
    }
    for (size_t i = 1; i < xs.size(); ++i) {
      xs[i] += xs[i - 1];
      ys[i] += ys[i - 1];
    }
  }
  std::vector<cv::Point2f> poly;
  poly.push_back(BevToPix(0.f, 0.f));
  for (size_t i = 0; i < xs.size(); ++i) {
    poly.push_back(BevToPix(xs[i], ys[i]));
  }
  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    segments_bev->emplace_back(poly[i], poly[i + 1]);
  }
}

}  // namespace

bool E2ETrainingStyleVisualizer::BuildDisplayBgrFromCameraFrame(
    const CameraFrame* frame, int resize_w, int resize_h, int crop_x,
    int crop_y, int crop_w, int crop_h, std::vector<cv::Mat>* display_bgr) {
  display_bgr->clear();
  if (frame == nullptr || frame->data_provider.size() < 6) {
    return false;
  }
  // BGR matches DataProvider after bgr8 fill and OpenCV imwrite.
  DataProvider::ImageOptions image_options;
  image_options.target_color = base::Color::BGR;
  base::Image8U image;
  for (int i = 0; i < 6; ++i) {
    frame->data_provider[i]->GetImage(image_options, &image);
    if (image.rows() <= 0 || image.cols() <= 0 || image.channels() != 3) {
      AERROR << "BuildDisplayBgrFromCameraFrame: invalid image cam " << i;
      return false;
    }
    const int ws = image.width_step();
    const int cols = image.cols();
    const int rows = image.rows();
    cv::Mat img(rows, cols, CV_8UC3);
    if (ws == cols * 3) {
      memcpy(img.data, image.cpu_data(),
             static_cast<size_t>(rows * ws) * sizeof(uint8_t));
    } else {
      for (int r = 0; r < rows; ++r) {
        memcpy(img.ptr(r), image.cpu_ptr(r),
               static_cast<size_t>(cols * 3) * sizeof(uint8_t));
      }
    }
    cv::Mat img_r;
    E2EUtil::Resize(&img, &img_r, resize_w, resize_h);
    cv::Rect roi(crop_x, crop_y, crop_w, crop_h);
    if (roi.x < 0 || roi.y < 0 || roi.x + roi.width > img_r.cols ||
        roi.y + roi.height > img_r.rows) {
      AERROR << "BuildDisplayBgrFromCameraFrame: crop out of range cam " << i;
      return false;
    }
    display_bgr->push_back(img_r(roi).clone());
  }
  return true;
}

bool E2ETrainingStyleVisualizer::SaveAll(
    const E2EOfflineVisInput& vis_input,
    const std::vector<base::ObjectPtr>& objects_lidar,
    const apollo::common::Trajectory& ego_traj,
    const base::BlobPtr<float>& map_class_blob,
    const base::BlobPtr<float>& map_pts_blob, int num_map_query,
    int num_map_classes, int map_pts_per_vec, float map_score_threshold,
    float agent_score_threshold, const float* lidar2img_6x16,
    TurnType turn_type) {
  if (!vis_input.save_visualization) {
    return true;
  }
  if (!apollo::cyber::common::EnsureDirectory(vis_input.output_dir)) {
    AERROR << "Failed to create vis dir: " << vis_input.output_dir << " : "
           << strerror(errno) << " (errno=" << errno << ")";
    return false;
  }
  const float agent_thr =
      agent_score_threshold > 0 ? agent_score_threshold : kAgentConfThre;
  const float map_thr =
      map_score_threshold > 0 ? map_score_threshold : kMapConfThr;

  cv::Mat bev(kBevSize, kBevSize, CV_8UC3, cv::Scalar(255, 255, 255));

  // Map vectors
  if (map_class_blob != nullptr && map_pts_blob != nullptr &&
      num_map_query > 0 && num_map_classes >= 3 && map_pts_per_vec > 0) {
    const float* mc = map_class_blob->cpu_data();
    const float* mp = map_pts_blob->cpu_data();
    const int map_pts_count = map_pts_blob->count();
    bool map_pts_normalized = false;
    if (map_pts_count > 0) {
      float min_v = std::numeric_limits<float>::infinity();
      float max_v = -std::numeric_limits<float>::infinity();
      for (int i = 0; i < map_pts_count; ++i) {
        const float v = mp[i];
        if (!std::isfinite(v)) {
          continue;
        }
        min_v = std::min(min_v, v);
        max_v = std::max(max_v, v);
      }
      // ONNX/TRT map pts are often normalized in [0,1].
      map_pts_normalized = std::isfinite(min_v) && std::isfinite(max_v) &&
                           min_v >= -1e-3f && max_v <= 1.001f;
    }
    for (int i = 0; i < num_map_query; ++i) {
      float sc = 0.0f;
      int lab = 0;
      for (int c = 0; c < num_map_classes; ++c) {
        const float p = SafeSigmoid(mc[i * num_map_classes + c]);
        if (p > sc) {
          sc = p;
          lab = c;
        }
      }
      if (sc < map_thr) {
        continue;
      }
      cv::Scalar col = MapColorBgr(lab);
      std::vector<cv::Point> pix;
      for (int p = 0; p < map_pts_per_vec; ++p) {
        float x = mp[i * map_pts_per_vec * 2 + p * 2];
        float y = mp[i * map_pts_per_vec * 2 + p * 2 + 1];
        if (map_pts_normalized) {
          x = x * (kMapXMax - kMapXMin) + kMapXMin;
          y = y * (kMapYMax - kMapYMin) + kMapYMin;
        }
        cv::Point2f pf = BevToPix(x, y);
        pix.push_back(cv::Point(cvRound(pf.x), cvRound(pf.y)));
      }
      for (size_t k = 1; k < pix.size(); ++k) {
        cv::line(bev, pix[k - 1], pix[k], col, 1, cv::LINE_AA);
      }
      for (const auto& pt : pix) {
        cv::circle(bev, pt, 1, col, -1, cv::LINE_AA);
      }
    }
  }

  // Objects (BEV + score filter like training)
  for (const auto& obj : objects_lidar) {
    if (obj == nullptr) {
      continue;
    }
    if (obj->confidence < agent_thr) {
      continue;
    }
    float cx = static_cast<float>(obj->center(0));
    float cy = static_cast<float>(obj->center(1));
    float cz = static_cast<float>(obj->center(2));
    if (std::fabs(cx) > 15.f || std::fabs(cy) > 30.f) {
      continue;
    }
    float l = obj->size(0);
    float w = obj->size(1);
    float h = obj->size(2);
    float yaw = obj->theta;
    std::array<Eigen::Vector3f, 8> corners;
    ComputeBoxCorners(cx, cy, cz, l, w, h, yaw, &corners);
    static const int kEdges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0},
                                      {4, 5}, {5, 6}, {6, 7}, {7, 4},
                                      {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (const auto& e : kEdges) {
      cv::Point2f a = BevToPix(corners[e[0]][0], corners[e[0]][1]);
      cv::Point2f b = BevToPix(corners[e[1]][0], corners[e[1]][1]);
      cv::line(bev, cv::Point(cvRound(a.x), cvRound(a.y)),
               cv::Point(cvRound(b.x), cvRound(b.y)), cv::Scalar(122, 0, 0), 1,
               cv::LINE_AA);
    }
  }

  DrawEgoCarBgr(&bev);

  // Pred ego trajectory (hot colormap style, segment-wise)
  std::vector<std::pair<cv::Point2f, cv::Point2f>> seg;
  BuildEgoSegments(ego_traj, vis_input.ego_traj_use_cumulative, &seg);
  for (size_t si = 0; si < seg.size(); ++si) {
    float t = seg.size() > 1
                  ? static_cast<float>(si) / static_cast<float>(seg.size() - 1)
                  : 0.f;
    float h = t * 170.f;
    cv::Scalar col;
    HsvToBgr(h, 0.9f, 0.95f, &col);
    cv::line(bev,
             cv::Point(cvRound(seg[si].first.x), cvRound(seg[si].first.y)),
             cv::Point(cvRound(seg[si].second.x), cvRound(seg[si].second.y)),
             col, 2, cv::LINE_AA);
  }

  // Multi-camera projection
  static const int kLinePairs[12][2] = {{0, 1}, {0, 3}, {0, 4}, {1, 2}, {1, 5},
                                        {3, 2}, {3, 7}, {4, 5}, {4, 7}, {2, 6},
                                        {5, 6}, {6, 7}};

  if (vis_input.display_bgr.size() != 6) {
    AWARN << "display_bgr size != 6, skip camera vis";
    return true;
  }

  (void)turn_type;

  std::vector<cv::Mat> cam_imgs_for_merge(6);

  // Index by deploy slot di (same as frame->data_provider[di] and k_data_[di*16]).
  for (int di = 0; di < 6; ++di) {
    const cv::Mat& img_in = vis_input.display_bgr[di];
    const float* L = lidar2img_6x16 + di * 16;
    cv::Mat draw = img_in.clone();

    for (const auto& obj : objects_lidar) {
      if (obj == nullptr || obj->confidence < agent_thr) {
        continue;
      }
      float cx = static_cast<float>(obj->center(0));
      float cy = static_cast<float>(obj->center(1));
      float cz = static_cast<float>(obj->center(2));
      if (std::fabs(cx) > 15.f || std::fabs(cy) > 30.f) {
        continue;
      }
      std::array<Eigen::Vector3f, 8> corners;
      ComputeBoxCorners(cx, cy, cz, obj->size(0), obj->size(1), obj->size(2),
                        obj->theta, &corners);
      std::vector<cv::Point2f> uv8(8);
      bool any = false;
      for (int k = 0; k < 8; ++k) {
        float u = 0, v = 0;
        if (ProjectPt(corners[k], L, &u, &v)) {
          uv8[k] = cv::Point2f(u, v);
          if (u >= 0 && v >= 0 && u < draw.cols && v < draw.rows) {
            any = true;
          }
        } else {
          uv8[k] = cv::Point2f(-1, -1);
        }
      }
      if (!any) {
        continue;
      }
      for (const auto& e : kLinePairs) {
        const cv::Point2f& pa = uv8[e[0]];
        const cv::Point2f& pb = uv8[e[1]];
        if (pa.x < 0 || pb.x < 0) {
          continue;
        }
        cv::line(draw, cv::Point(cvRound(pa.x), cvRound(pa.y)),
                 cv::Point(cvRound(pb.x), cvRound(pb.y)),
                 cv::Scalar(122, 0, 0), 1, cv::LINE_AA);
      }
    }

    if (di == 0) {
      std::vector<Eigen::Vector4f> hc;
      std::vector<float> xs, ys;
      for (int i = 0; i < ego_traj.trajectory_point_size(); ++i) {
        xs.push_back(ego_traj.trajectory_point(i).path_point().x());
        ys.push_back(ego_traj.trajectory_point(i).path_point().y());
      }
      if (vis_input.ego_traj_use_cumulative) {
        for (size_t i = 0; i < xs.size(); ++i) {
          if (std::fabs(xs[i]) < 0.01f) {
            xs[i] = 0.f;
          }
          if (std::fabs(ys[i]) < 0.01f) {
            ys[i] = 0.f;
          }
        }
        for (size_t i = 1; i < xs.size(); ++i) {
          xs[i] += xs[i - 1];
          ys[i] += ys[i - 1];
        }
      }
      hc.push_back(Eigen::Vector4f(0.3f, 0.f, -1.f, 1.f));
      for (size_t i = 0; i < xs.size(); ++i) {
        hc.push_back(Eigen::Vector4f(xs[i], ys[i], -1.f, 1.f));
      }
      std::vector<cv::Point2f> uv_traj;
      for (const auto& q : hc) {
        float X = L[0] * q[0] + L[1] * q[1] + L[2] * q[2] + L[3] * q[3];
        float Y = L[4] * q[0] + L[5] * q[1] + L[6] * q[2] + L[7] * q[3];
        float Z = L[8] * q[0] + L[9] * q[1] + L[10] * q[2] + L[11] * q[3];
        if (Z <= 1e-5f) {
          continue;
        }
        uv_traj.push_back(cv::Point2f(X / Z, Y / Z));
      }
      if (uv_traj.size() > 1) {
        DrawPolylineGradientBgr(&draw, uv_traj, 90.f, 270.f);
      }
    }

    cam_imgs_for_merge[di] = draw;
  }

  // Merge: cam strip + BEV → single composite image
  constexpr int kMergeCamW = 2133;
  constexpr int kMergeCamH = 760;
  for (int i = 0; i < 6; ++i) {
    if (cam_imgs_for_merge[i].empty() ||
        cam_imgs_for_merge[i].type() != CV_8UC3) {
      AERROR << "Merge: invalid camera mat at index " << i;
      return false;
    }
  }
  cv::Mat pred_img = bev.clone();
  cv::copyMakeBorder(pred_img, pred_img, 10, 10, 10, 10, cv::BORDER_CONSTANT,
                     cv::Scalar(0, 0, 0));
  cv::Mat top, down, cam_all;
  // Deploy slots: 2=left_front, 0=front, 1=right_front / 4=left_rear, 3=rear,
  // 5=right_rear (matches e2e_config channel list order).
  cv::hconcat(std::vector<cv::Mat>{cam_imgs_for_merge[2], cam_imgs_for_merge[0],
                                    cam_imgs_for_merge[1]},
              top);
  cv::hconcat(std::vector<cv::Mat>{cam_imgs_for_merge[4], cam_imgs_for_merge[3],
                                    cam_imgs_for_merge[5]},
              down);
  cv::vconcat(top, down, cam_all);
  cv::Mat cam_resized;
  cv::resize(cam_all, cam_resized, cv::Size(kMergeCamW, kMergeCamH));
  cv::Mat pred_scaled;
  cv::resize(pred_img, pred_scaled, cv::Size(kMergeCamH, kMergeCamH));
  cv::Mat merged;
  cv::hconcat(cam_resized, pred_scaled, merged);
  std::string merge_path =
      vis_input.output_dir + "/" + std::to_string(vis_input.frame_index) + ".png";
  if (!cv::imwrite(merge_path, merged)) {
    AERROR << "Failed to write " << merge_path;
    return false;
  }
  AINFO << "Saved visualization to " << merge_path;
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
