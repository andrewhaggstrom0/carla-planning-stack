#pragma once

#include <limits>
#include <vector>

#include "carla_plan/frenet_planner.hpp"
#include "carla_plan/prediction.hpp"

namespace carla_plan {

// Ego footprint = n circles along the body that together cover its rectangle. Trajectory points
// are REAR-AXLE poses (the planner's reference point), so the body centre is rear_to_center ahead.
struct CollisionParams {
  double ego_length = 4.9;       // m  } Lincoln MKZ bounding box (CARLA vehicle.lincoln.mkz_2020)
  double ego_width = 2.1;        // m  }
  double rear_to_center = 1.389; // m, rear axle -> body centre along the heading
  int n_circles = 3;
  double safety_margin = 0.3;    // m, hard: clearance below this counts as a collision
  double soft_distance = 2.0;    // m, clearance below this adds proximity cost
};

// Centres (body frame offsets from the rear axle along the heading) and common radius.
struct Footprint {
  std::vector<double> offsets;
  double radius = 0.0;
};
Footprint make_footprint(const CollisionParams& p);

// Distance from the point (px, py) to an oriented box (0 if inside).
double point_box_distance(double px, double py, double bx, double by, double byaw, double length,
                          double width);

// Smallest gap between the ego footprint at rear-axle pose (x, y, yaw) and one obstacle box.
// Negative = the circles overlap the box.
double clearance(const Footprint& fp, double x, double y, double yaw, const PredictedPose& ob,
                 double ob_length, double ob_width);

struct CollisionResult {
  bool collides = false;
  int index = -1;          // first trajectory point that hit
  int obstacle_id = -1;    // which obstacle
  double min_clearance = std::numeric_limits<double>::infinity();
  double cost = 0.0;       // sum over points of max(0, soft_distance - clearance)^2 * dt
};

// Check a trajectory against predictions on the same time grid (points[i] <-> poses[i]).
CollisionResult check_collisions(const Trajectory& tr, const std::vector<Prediction>& predictions,
                                 const CollisionParams& p);

}  // namespace carla_plan
