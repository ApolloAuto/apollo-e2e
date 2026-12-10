#include "modules/e2e/planners/adversa/carla_trajectory.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "Eigen/Cholesky"
#include "Eigen/Core"

namespace apollo {
namespace perception {
namespace camera {
namespace {

// ADVersa_Plan-main/hugsim/run_resampled_controller.py and
// third_party/HUGSIM/sim/ilqr/lqr{,_solver}.py. Use Apollo FLU throughout.
constexpr int kSteps = 16;
constexpr double kDt = 0.25;
using State = Eigen::Matrix<double, 5, 1>;  // x, y, yaw, speed, wheel angle
using Input = Eigen::Vector2d;              // acceleration, wheel angle rate
using States = std::array<State, kSteps + 1>;
using Inputs = std::array<Input, kSteps>;
using StateMatrix = Eigen::Matrix<double, 5, 5>;
using InputMatrix = Eigen::Matrix<double, 5, 2>;
using Gain = Eigen::Matrix<double, 2, 5>;
enum { X, Y, YAW, SPEED, STEER };

double Wrap(double angle) { return std::remainder(angle, 2.0 * M_PI); }

bool MakeReference(const apollo::common::Trajectory& poses, States* reference) {
  if (poses.trajectory_point_size() != kSteps / 2) {
    return false;
  }
  reference->front().setZero();
  for (int i = 0; i < poses.trajectory_point_size(); ++i) {
    const auto& point = poses.trajectory_point(i);
    const auto& xy = point.path_point();
    if (!xy.has_x() || !xy.has_y() || !std::isfinite(xy.x()) ||
        !std::isfinite(xy.y()) || point.relative_time() != (i + 1) * 2 * kDt) {
      return false;
    }
    const State& previous = (*reference)[2 * i];
    const Eigen::Vector2d delta = Eigen::Vector2d(xy.x(), xy.y()) -
                                  previous.head<2>();
    double yaw = std::atan2(delta.y(), delta.x());
    if (yaw > M_PI_2) yaw -= M_PI;
    if (yaw < -M_PI_2) yaw += M_PI;
    for (int j = 1; j <= 2; ++j) {
      State& state = (*reference)[2 * i + j];
      state.setZero();
      state.head<2>() = previous.head<2>() + (0.5 * j) * delta;
      state[YAW] = yaw;
    }
  }
  return true;
}

State Propagate(const State& state, double wheelbase, double max_wheel_angle,
                Input* input) {
  // Apollo publishes this trajectory in DRIVE. Keep the bicycle in forward
  // gear when the learned reference briefly runs behind the rear axle.
  const double accel = std::clamp((*input)[0], -3.0, 3.0);
  const double rate = std::clamp((*input)[1], -0.4, 0.4);
  const double ds = kDt * state[SPEED];
  State next;
  next << state[X] + ds * std::cos(state[YAW]),
          state[Y] + ds * std::sin(state[YAW]),
          Wrap(state[YAW] + ds * std::tan(state[STEER]) / wheelbase),
          std::max(0.0, state[SPEED] + kDt * accel),
          std::clamp(state[STEER] + kDt * rate, -max_wheel_angle, max_wheel_angle);
  *input = (next.tail<2>() - state.tail<2>()) / kDt;
  return next;
}

StateMatrix Linearize(const State& state, double wheelbase) {
  const double v = std::max(0.01, state[SPEED]);
  const double c = std::cos(state[YAW]), s = std::sin(state[YAW]);
  const double wheel_cos = std::cos(state[STEER]);
  StateMatrix a = StateMatrix::Identity();
  a(X, YAW) = -kDt * v * s;
  a(X, SPEED) = kDt * c;
  a(Y, YAW) = kDt * v * c;
  a(Y, SPEED) = kDt * s;
  a(YAW, SPEED) = kDt * std::tan(state[STEER]) / wheelbase;
  a(YAW, STEER) = kDt * v / (wheelbase * wheel_cos * wheel_cos);
  return a;
}

bool Fit(const States& reference, double wheelbase, double max_wheel_angle,
         States* states, Inputs* inputs) {
  StateMatrix q = StateMatrix::Zero();
  q.diagonal() << 1, 1, 10, 0, 0;
  const Eigen::Matrix2d r = Input(1, 10).asDiagonal();
  InputMatrix b = InputMatrix::Zero();
  b(SPEED, 0) = b(STEER, 1) = kDt;
  for (int k = 0; k < kSteps; ++k) {
    (*inputs)[k].setZero();
    (*states)[k + 1] = Propagate((*states)[k], wheelbase, max_wheel_angle,
                                 &(*inputs)[k]);
  }
  std::array<Gain, kSteps> feedback;
  Inputs feedforward;
  for (int iteration = 0; iteration < 100; ++iteration) {
    StateMatrix p = q + StateMatrix::Identity();
    State error = states->back() - reference.back();
    error[YAW] = Wrap(error[YAW]);
    State gradient = q * error;
    for (int k = kSteps - 1; k >= 0; --k) {
      const StateMatrix a = Linearize((*states)[k], wheelbase);
      const Gain cross = b.transpose() * p * a;
      const Eigen::Matrix2d h = r + Eigen::Matrix2d::Identity() +
                                b.transpose() * p * b;
      const auto solve = h.ldlt();
      feedback[k] = solve.solve(-cross);
      feedforward[k] = solve.solve(-r * (*inputs)[k] - b.transpose() * gradient);
      error = (*states)[k] - reference[k];
      error[YAW] = Wrap(error[YAW]);
      gradient = (q * error + a.transpose() * gradient +
                  cross.transpose() * feedforward[k]).eval();
      p = (q + StateMatrix::Identity() + a.transpose() * p * a +
           cross.transpose() * feedback[k]).eval();
    }
    State next = states->front();
    double change_squared = 0.0;
    for (int k = 0; k < kSteps; ++k) {
      State difference = next - (*states)[k];
      difference[YAW] = Wrap(difference[YAW]);
      Input input = (*inputs)[k] + feedback[k] * difference + feedforward[k];
      if (!input.allFinite()) return false;
      (*states)[k] = next;
      next = Propagate(next, wheelbase, max_wheel_angle, &input);
      change_squared += (input - (*inputs)[k]).squaredNorm();
      (*inputs)[k] = input;
    }
    states->back() = next;
    if (change_squared < 1e-12) break;
  }
  return true;
}

}  // namespace

bool BuildAdversaCarlaTrajectory(const apollo::common::Trajectory& model_poses,
                                 double speed, double wheel_angle,
                                 double wheelbase, double max_wheel_angle,
                                 apollo::common::Trajectory* trajectory) {
  if (!trajectory || !std::isfinite(speed) || speed < 0.0 ||
      !std::isfinite(wheel_angle) || !std::isfinite(wheelbase) ||
      wheelbase <= 0.0 || !std::isfinite(max_wheel_angle) ||
      max_wheel_angle <= 0.0 || max_wheel_angle >= M_PI_2) {
    return false;
  }
  States reference, states;
  Inputs inputs;
  if (!MakeReference(model_poses, &reference)) return false;
  states.front() << 0, 0, 0, speed,
      std::clamp(wheel_angle, -max_wheel_angle, max_wheel_angle);
  if (!Fit(reference, wheelbase, max_wheel_angle, &states, &inputs)) return false;

  apollo::common::Trajectory result;
  for (int k = 0; k <= kSteps; ++k) {
    const State& state = states[k];
    auto* point = result.add_trajectory_point();
    auto* path = point->mutable_path_point();
    path->set_x(state[X]);
    path->set_y(state[Y]);
    path->set_theta(state[YAW]);
    path->set_kappa(std::tan(state[STEER]) / wheelbase);
    point->set_v(state[SPEED]);
    point->set_a(k == kSteps ? 0.0 : inputs[k][0]);
    point->set_steer(state[STEER]);
    point->set_relative_time(k * kDt);
  }
  trajectory->Swap(&result);
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
