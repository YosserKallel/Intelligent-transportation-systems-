"""Kinematic bicycle model and simplified energy model for a highway truck."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class TruckConfig:
    """Physical parameters for a medium/heavy autonomous highway truck."""

    wheelbase_m: float = 4.5
    length_m: float = 9.0
    width_m: float = 2.5
    mass_kg: float = 18000.0
    max_accel_mps2: float = 1.6
    max_decel_mps2: float = 4.5
    max_steer_rad: float = math.radians(28.0)
    max_speed_mps: float = 25.0  # 90 km/h hard cap
    lane_width_m: float = 3.7
    num_lanes: int = 3
    drag_coeff: float = 0.65
    frontal_area_m2: float = 7.8
    rolling_resistance: float = 0.007


@dataclass
class TruckState:
    """Instantaneous pose and motion state of the ego truck."""

    x: float
    y: float
    yaw: float
    speed: float
    lane_id: int
    acceleration: float = 0.0
    steering_angle: float = 0.0
    fuel_rate_lps: float = 0.0


class TruckKinematicModel:
    """Discrete-time kinematic bicycle model with simplified fuel estimation."""

    def __init__(self, config: TruckConfig | None = None) -> None:
        self.config = config or TruckConfig()

    def lane_from_y(self, y: float) -> int:
        idx = int(y // self.config.lane_width_m)
        return max(0, min(self.config.num_lanes - 1, idx))

    def lane_center_y(self, lane_id: int) -> float:
        clamped = max(0, min(self.config.num_lanes - 1, lane_id))
        return (clamped + 0.5) * self.config.lane_width_m

    def estimate_fuel_rate_lps(self, speed: float, accel: float) -> float:
        """Physics-inspired fuel rate estimate in liters per second (L/s)."""
        rho_air = 1.225
        g = 9.81
        f_drag = 0.5 * rho_air * self.config.drag_coeff * self.config.frontal_area_m2 * (speed ** 2)
        f_roll = self.config.rolling_resistance * self.config.mass_kg * g
        f_inertia = self.config.mass_kg * max(0.0, accel)
        tractive_power_w = max(0.0, (f_drag + f_roll + f_inertia) * speed)

        # Diesel energy density ~35.8 MJ/L with ~38% drivetrain thermal efficiency
        idle_rate = 0.00055  # ~2.0 L/h at idle
        effective_energy_j_per_l = 35.8e6 * 0.38
        return idle_rate + (tractive_power_w / effective_energy_j_per_l)

    def step(
        self,
        state: TruckState,
        throttle: float,
        brake: float,
        steer: float,
        dt: float,
    ) -> TruckState:
        """Advance the truck state by `dt` seconds given normalized control commands."""
        throttle = max(0.0, min(1.0, throttle))
        brake = max(0.0, min(1.0, brake))
        steer = max(-1.0, min(1.0, steer))

        # Net longitudinal acceleration with gentle aerodynamic/rolling drag
        drag_decel = 0.00025 * (state.speed ** 2) + 0.06
        accel = (
            throttle * self.config.max_accel_mps2
            - brake * self.config.max_decel_mps2
            - (drag_decel if state.speed > 0.1 else 0.0)
        )
        new_speed = max(0.0, min(self.config.max_speed_mps, state.speed + accel * dt))

        steer_angle = steer * self.config.max_steer_rad
        yaw_rate = (new_speed / self.config.wheelbase_m) * math.tan(steer_angle)
        new_yaw = state.yaw + yaw_rate * dt

        avg_speed = 0.5 * (state.speed + new_speed)
        avg_yaw = 0.5 * (state.yaw + new_yaw)
        new_x = state.x + avg_speed * math.cos(avg_yaw) * dt
        new_y = state.y + avg_speed * math.sin(avg_yaw) * dt

        # Keep inside road boundaries
        min_y = 0.5 * self.config.width_m
        max_y = self.config.num_lanes * self.config.lane_width_m - 0.5 * self.config.width_m
        new_y = max(min_y, min(max_y, new_y))

        fuel_rate = self.estimate_fuel_rate_lps(new_speed, accel)
        return TruckState(
            x=new_x,
            y=new_y,
            yaw=new_yaw,
            speed=new_speed,
            lane_id=self.lane_from_y(new_y),
            acceleration=accel,
            steering_angle=steer_angle,
            fuel_rate_lps=fuel_rate,
        )
