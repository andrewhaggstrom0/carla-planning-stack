#pragma once

#include <vector>

namespace carla_plan {

// Another road user as the planner sees it at time 0 (from CARLA ground truth for now).
// Pose is the CENTRE of its bounding box; yaw and yaw_rate follow the same convention as the ego.
struct ObstacleState {
  int id = -1;
  double x = 0.0, y = 0.0, yaw = 0.0;  // m, m, rad
  double v = 0.0;                      // m/s along its heading
  double yaw_rate = 0.0;               // rad/s (used by CTRV only)
  double length = 4.5, width = 2.0;    // m, full bounding-box size
};

struct PredictedPose {
  double t = 0.0, x = 0.0, y = 0.0, yaw = 0.0;
};

struct Prediction {
  int id = -1;
  double length = 0.0, width = 0.0;
  std::vector<PredictedPose> poses;  // poses[i] is at t = i * dt, same grid as planner trajectories
};

enum class MotionModel {
  ConstantVelocity,  // straight line at constant speed: simple, over-predicts on curves
  CTRV,              // constant turn rate and velocity: follows an arc, better on curves/turns
};

struct PredictionParams {
  MotionModel model = MotionModel::CTRV;
  double horizon = 5.0;        // s, match LatticeParams::horizon
  double dt = 0.1;             // s, match LatticeParams::dt
  double max_yaw_rate = 1.0;   // rad/s, clamp noisy yaw rates (a car at 5 m/s: R = 5 m)
};

Prediction predict(const ObstacleState& ob, const PredictionParams& p);
std::vector<Prediction> predict_all(const std::vector<ObstacleState>& obs, const PredictionParams& p);

}  // namespace carla_plan
