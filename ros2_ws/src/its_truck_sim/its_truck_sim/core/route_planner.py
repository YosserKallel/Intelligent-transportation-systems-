"""Python implementation of the smooth highway route planner (mirrors C++ node)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, List

from .traffic_sim import TrafficVehicle


@dataclass
class Waypoint:
    """Single reference waypoint along the planned highway path."""

    x: float
    y: float
    target_speed: float


@dataclass
class PlannerConfig:
    """Configuration matching `its_route_planner::PlannerConfig` in C++."""

    lane_width_m: float = 3.7
    num_lanes: int = 3
    planning_horizon_m: float = 90.0
    waypoint_spacing_m: float = 3.0
    lane_change_distance_m: float = 45.0
    min_safe_gap_m: float = 18.0
    time_headway_s: float = 2.0
    max_speed_mps: float = 22.2
    ego_half_length_m: float = 4.5


class HighwayRoutePlanner:
    """Generates smooth cubic Hermite waypoints and headway-safe speed targets."""

    def __init__(self, config: PlannerConfig | None = None) -> None:
        self.config = config or PlannerConfig()

    def lane_center_y(self, lane_id: int) -> float:
        clamped = max(0, min(self.config.num_lanes - 1, lane_id))
        return (clamped + 0.5) * self.config.lane_width_m

    def compute_safe_speed(
        self,
        ego_x: float,
        ego_speed: float,
        target_lane: int,
        desired_speed: float,
        traffic: Iterable[TrafficVehicle],
    ) -> float:
        """Adapt reference speed to keep a safe time headway behind a lead vehicle."""
        capped_speed = max(0.0, min(desired_speed, self.config.max_speed_mps))
        nearest_gap = float("inf")
        lead_speed = capped_speed

        for veh in traffic:
            if veh.lane_id != target_lane:
                continue
            gap = (veh.x - 0.5 * veh.length) - (ego_x + self.config.ego_half_length_m)
            if 0.0 < gap < nearest_gap:
                nearest_gap = gap
                lead_speed = veh.speed

        desired_gap = self.config.min_safe_gap_m + ego_speed * self.config.time_headway_s
        if nearest_gap < desired_gap * 1.4:
            if nearest_gap <= self.config.min_safe_gap_m:
                capped_speed = min(capped_speed, max(0.0, lead_speed - 3.0))
            else:
                denom = max(1.0, desired_gap * 1.4 - self.config.min_safe_gap_m)
                alpha = max(0.0, min(1.0, (nearest_gap - self.config.min_safe_gap_m) / denom))
                blended = lead_speed + alpha * (capped_speed - lead_speed)
                capped_speed = min(capped_speed, blended)

        return max(0.0, capped_speed)

    def plan(
        self,
        ego_x: float,
        ego_y: float,
        ego_speed: float,
        target_lane: int,
        desired_speed: float,
        traffic: Iterable[TrafficVehicle],
    ) -> List[Waypoint]:
        """Generate a smooth forward waypoint sequence toward `target_lane`."""
        target_y = self.lane_center_y(target_lane)
        lateral_delta = target_y - ego_y

        transition_length = max(
            self.config.lane_change_distance_m,
            max(ego_speed, 8.0) * 3.2,
        )

        safe_speed = self.compute_safe_speed(
            ego_x, ego_speed, target_lane, desired_speed, traffic
        )

        num_points = max(
            2, int(math.ceil(self.config.planning_horizon_m / self.config.waypoint_spacing_m))
        )

        waypoints: List[Waypoint] = []
        for i in range(1, num_points + 1):
            ds = i * self.config.waypoint_spacing_m
            u = max(0.0, min(1.0, ds / transition_length))
            smooth_step = (3.0 * u * u) - (2.0 * u * u * u)

            wp_y = target_y if abs(lateral_delta) < 0.05 else (ego_y + lateral_delta * smooth_step)
            waypoints.append(Waypoint(x=ego_x + ds, y=wp_y, target_speed=safe_speed))

        return waypoints
