#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace its_route_planner {

struct Waypoint2D {
  double x{0.0};
  double y{0.0};
  double target_speed{0.0};
};

struct ObstacleSummary {
  double x{0.0};
  double y{0.0};
  double speed{0.0};
  int lane_id{0};
  double length{4.5};
};

struct PlannerConfig {
  double lane_width{3.7};
  int num_lanes{3};
  double planning_horizon_m{90.0};
  double waypoint_spacing_m{3.0};
  double lane_change_distance_m{45.0};
  double min_safe_gap_m{18.0};
  double time_headway_s{2.0};
  double max_speed_mps{22.2};  // ~80 km/h highway truck cruise limit
};

/**
 * Highway route and local waypoint planner for an autonomous truck.
 *
 * Uses a smooth cubic Hermite transition (3u^2 - 2u^3) for lane changes so
 * lateral velocity starts and ends smoothly at zero, and adapts the reference
 * speed when a slower lead vehicle is detected ahead in the target lane.
 */
class HighwayRoutePlanner {
 public:
  explicit HighwayRoutePlanner(const PlannerConfig &config = PlannerConfig())
      : config_(config) {}

  double lane_center_y(int lane_id) const {
    const int clamped = std::clamp(lane_id, 0, config_.num_lanes - 1);
    return (static_cast<double>(clamped) + 0.5) * config_.lane_width;
  }

  std::vector<Waypoint2D> plan(
      double ego_x,
      double ego_y,
      double ego_speed,
      int target_lane,
      double desired_speed,
      const std::vector<ObstacleSummary> &traffic) const {
    const double target_y = lane_center_y(target_lane);
    const double lateral_delta = target_y - ego_y;

    // Scale lane-change length gently with speed to keep lateral acceleration comfortable.
    const double transition_length = std::max(
        config_.lane_change_distance_m,
        std::max(ego_speed, 8.0) * 3.2);

    const double safe_speed = compute_safe_speed(
        ego_x, ego_speed, target_lane, desired_speed, traffic);

    const int num_points = std::max(
        2, static_cast<int>(std::ceil(config_.planning_horizon_m / config_.waypoint_spacing_m)));

    std::vector<Waypoint2D> waypoints;
    waypoints.reserve(static_cast<std::size_t>(num_points));

    for (int i = 1; i <= num_points; ++i) {
      const double ds = static_cast<double>(i) * config_.waypoint_spacing_m;
      const double u = std::clamp(ds / transition_length, 0.0, 1.0);
      const double smooth_step = (3.0 * u * u) - (2.0 * u * u * u);

      Waypoint2D wp;
      wp.x = ego_x + ds;
      wp.y = (std::abs(lateral_delta) < 0.05) ? target_y : (ego_y + lateral_delta * smooth_step);
      wp.target_speed = safe_speed;
      waypoints.push_back(wp);
    }

    return waypoints;
  }

 private:
  double compute_safe_speed(
      double ego_x,
      double ego_speed,
      int target_lane,
      double desired_speed,
      const std::vector<ObstacleSummary> &traffic) const {
    double capped_speed = std::clamp(desired_speed, 0.0, config_.max_speed_mps);
    double nearest_gap = std::numeric_limits<double>::infinity();
    double lead_speed = capped_speed;

    for (const auto &veh : traffic) {
      if (veh.lane_id != target_lane) {
        continue;
      }
      const double gap = (veh.x - 0.5 * veh.length) - (ego_x + 4.5);
      if (gap > 0.0 && gap < nearest_gap) {
        nearest_gap = gap;
        lead_speed = veh.speed;
      }
    }

    const double desired_gap = config_.min_safe_gap_m + ego_speed * config_.time_headway_s;
    if (nearest_gap < desired_gap * 1.4) {
      if (nearest_gap <= config_.min_safe_gap_m) {
        capped_speed = std::min(capped_speed, std::max(0.0, lead_speed - 3.0));
      } else {
        const double alpha = std::clamp(
            (nearest_gap - config_.min_safe_gap_m) /
                std::max(1.0, desired_gap * 1.4 - config_.min_safe_gap_m),
            0.0,
            1.0);
        const double blended = lead_speed + alpha * (capped_speed - lead_speed);
        capped_speed = std::min(capped_speed, blended);
      }
    }

    return std::max(0.0, capped_speed);
  }

  PlannerConfig config_;
};

}  // namespace its_route_planner
