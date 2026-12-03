"""Longitudinal PID and lateral Pure Pursuit vehicle controller for a truck."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .route_planner import Waypoint
from .truck_model import TruckState


@dataclass
class ControllerConfig:
    """Tuned longitudinal PID and lateral Pure Pursuit parameters."""

    kp_speed: float = 0.45
    ki_speed: float = 0.05
    kd_speed: float = 0.08
    integral_limit: float = 5.0
    wheelbase_m: float = 4.5
    max_steer_rad: float = math.radians(28.0)
    min_lookahead_m: float = 12.0
    lookahead_gain_s: float = 0.85


@dataclass
class ControlCommand:
    """Normalized actuator commands compatible with both standalone and CARLA."""

    throttle: float
    brake: float
    steer: float


class TruckController:
    """Combines longitudinal PID speed tracking with Pure Pursuit steering."""

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.config = config or ControllerConfig()
        self._speed_integral = 0.0
        self._prev_speed_error = 0.0

    def reset(self) -> None:
        self._speed_integral = 0.0
        self._prev_speed_error = 0.0

    def _select_lookahead_waypoint(
        self,
        ego: TruckState,
        waypoints: Sequence[Waypoint],
    ) -> Waypoint:
        lookahead = self.config.min_lookahead_m + self.config.lookahead_gain_s * ego.speed
        for wp in waypoints:
            dist = math.hypot(wp.x - ego.x, wp.y - ego.y)
            if dist >= lookahead:
                return wp
        return waypoints[-1]

    def compute_control(
        self,
        ego: TruckState,
        waypoints: Sequence[Waypoint],
        dt: float,
    ) -> ControlCommand:
        """Compute throttle, brake, and steering commands for the current cycle."""
        if not waypoints:
            return ControlCommand(throttle=0.0, brake=0.5, steer=0.0)

        target_wp = self._select_lookahead_waypoint(ego, waypoints)

        # --- 1. Longitudinal PID speed control ---
        speed_error = target_wp.target_speed - ego.speed
        self._speed_integral = max(
            -self.config.integral_limit,
            min(self.config.integral_limit, self._speed_integral + speed_error * dt),
        )
        derivative = (speed_error - self._prev_speed_error) / max(dt, 1e-3)
        self._prev_speed_error = speed_error

        lon_output = (
            self.config.kp_speed * speed_error
            + self.config.ki_speed * self._speed_integral
            + self.config.kd_speed * derivative
        )

        if lon_output >= 0.0:
            throttle = min(1.0, lon_output)
            brake = 0.0
        else:
            throttle = 0.0
            brake = min(1.0, -lon_output)

        # --- 2. Lateral Pure Pursuit steering control ---
        dx = target_wp.x - ego.x
        dy = target_wp.y - ego.y
        ld = max(1.0, math.hypot(dx, dy))
        angle_to_target = math.atan2(dy, dx)
        alpha = math.atan2(
            math.sin(angle_to_target - ego.yaw),
            math.cos(angle_to_target - ego.yaw),
        )

        steer_rad = math.atan2(2.0 * self.config.wheelbase_m * math.sin(alpha), ld)
        steer_norm = max(-1.0, min(1.0, steer_rad / self.config.max_steer_rad))

        return ControlCommand(throttle=throttle, brake=brake, steer=steer_norm)
