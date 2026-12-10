/******************************************************************************
 * E2E safety / operator-visible terminal logging (AINFO/AWARN, edge-triggered).
 *****************************************************************************/
#pragma once

#include <string>
#include <unordered_set>

#include "cyber/common/log.h"

namespace apollo {
namespace perception {
namespace camera {

/** Active hold-stop / degraded reasons (for edge-triggered terminal logs). */
enum class E2ESafetyStopReason {
  kNone = 0,
  kOffMap,
  kNoRouting,
  kDestination,
  kStopLine,
  kObstacle,
  kCameraMissing,
  kCameraFillFailed,
  kLocalizationInvalid,
  kReverse,
  kTrajectoryInvalid,
  kPlannerFailed,
  kPadStop,
};

inline const char *E2ESafetyStopReasonLabel(E2ESafetyStopReason r) {
  switch (r) {
    case E2ESafetyStopReason::kOffMap:
      return "OFF_MAP";
    case E2ESafetyStopReason::kNoRouting:
      return "NO_ROUTING";
    case E2ESafetyStopReason::kDestination:
      return "DESTINATION";
    case E2ESafetyStopReason::kStopLine:
      return "STOP_LINE";
    case E2ESafetyStopReason::kObstacle:
      return "OBSTACLE";
    case E2ESafetyStopReason::kCameraMissing:
      return "CAMERA_MISSING";
    case E2ESafetyStopReason::kCameraFillFailed:
      return "CAMERA_FILL_FAILED";
    case E2ESafetyStopReason::kLocalizationInvalid:
      return "LOCALIZATION_INVALID";
    case E2ESafetyStopReason::kReverse:
      return "REVERSE";
    case E2ESafetyStopReason::kTrajectoryInvalid:
      return "TRAJECTORY_INVALID";
    case E2ESafetyStopReason::kPlannerFailed:
      return "PLANNER_FAILED";
    case E2ESafetyStopReason::kPadStop:
      return "PAD_STOP";
    default:
      return "NONE";
  }
}

/** Logs stop-reason transitions once (enter/leave) to the terminal via AWARN/AINFO. */
class E2ESafetyTerminalReporter {
 public:
  void UpdateStopReason(E2ESafetyStopReason reason,
                        const std::string &detail = "") {
    if (reason == active_stop_) {
      return;
    }
    if (active_stop_ != E2ESafetyStopReason::kNone) {
      AWARN << "[E2E_SAFETY] Hold-stop cleared, was "
            << E2ESafetyStopReasonLabel(active_stop_);
    }
    active_stop_ = reason;
    if (reason == E2ESafetyStopReason::kNone) {
      return;
    }
    AWARN << "[E2E_SAFETY] Hold-stop ACTIVE reason="
          << E2ESafetyStopReasonLabel(reason);
    if (!detail.empty()) {
      AWARN << "[E2E_SAFETY]   detail: " << detail;
    }
  }

  void ReportNanOnce(const std::string &source, const std::string &detail) {
    if (reported_nan_sources_.count(source) != 0) {
      return;
    }
    reported_nan_sources_.insert(source);
    AERROR << "[E2E_SAFETY] NaN/Inf detected source=" << source << " "
           << detail;
  }

  void ClearNanLatch(const std::string &source) {
    reported_nan_sources_.erase(source);
  }

 private:
  E2ESafetyStopReason active_stop_ = E2ESafetyStopReason::kNone;
  std::unordered_set<std::string> reported_nan_sources_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
