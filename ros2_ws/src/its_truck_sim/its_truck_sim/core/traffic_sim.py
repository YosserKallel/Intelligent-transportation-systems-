"""Multi-lane highway traffic simulation using the Intelligent Driver Model (IDM)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List


@dataclass
class TrafficVehicle:
    """State of a surrounding highway vehicle."""

    id: int
    x: float
    y: float
    speed: float
    desired_speed: float
    lane_id: int
    length: float = 4.6
    width: float = 1.9
    vehicle_type: str = "car"


class HighwayTrafficSimulator:
    """Simulates surrounding highway vehicles with IDM car-following dynamics."""

    def __init__(
        self,
        num_lanes: int = 3,
        lane_width_m: float = 3.7,
        vehicles: List[TrafficVehicle] | None = None,
    ) -> None:
        self.num_lanes = num_lanes
        self.lane_width_m = lane_width_m
        self.vehicles: List[TrafficVehicle] = (
            list(vehicles) if vehicles is not None else self._default_scenario()
        )

    def lane_center_y(self, lane_id: int) -> float:
        return (lane_id + 0.5) * self.lane_width_m

    def _default_scenario(self) -> List[TrafficVehicle]:
        """Structured multi-lane highway scenario that triggers overtaking and merging."""
        specs = [
            # (id, x, lane, speed, desired_speed, length, width, type)
            (1, 95.0, 0, 14.0, 14.0, 8.5, 2.5, "slow_truck"),
            (2, 265.0, 0, 15.0, 15.0, 8.5, 2.5, "slow_truck"),
            (3, 520.0, 0, 13.5, 13.5, 8.5, 2.5, "slow_truck"),
            (4, 790.0, 0, 14.5, 14.5, 8.5, 2.5, "slow_truck"),
            (5, 30.0, 1, 18.5, 18.5, 4.6, 1.9, "car"),
            (6, 220.0, 1, 16.5, 16.5, 4.8, 2.0, "van"),
            (7, 450.0, 1, 19.5, 19.5, 4.6, 1.9, "car"),
            (8, 690.0, 1, 17.5, 17.5, 4.8, 2.0, "van"),
            (9, -20.0, 2, 26.0, 26.0, 4.5, 1.9, "fast_car"),
            (10, 310.0, 2, 25.5, 25.5, 4.5, 1.9, "fast_car"),
            (11, 610.0, 2, 24.5, 24.5, 4.5, 1.9, "fast_car"),
        ]
        return [
            TrafficVehicle(
                id=vid,
                x=x,
                y=self.lane_center_y(lane),
                speed=speed,
                desired_speed=des_speed,
                lane_id=lane,
                length=length,
                width=width,
                vehicle_type=vtype,
            )
            for vid, x, lane, speed, des_speed, length, width, vtype in specs
        ]

    @staticmethod
    def _idm_acceleration(
        speed: float,
        desired_speed: float,
        gap_m: float | None,
        delta_v: float,
        max_accel: float = 1.4,
        comfortable_decel: float = 2.0,
        min_gap_m: float = 4.0,
        time_headway_s: float = 1.5,
    ) -> float:
        """Compute longitudinal acceleration using the Intelligent Driver Model (IDM)."""
        free_term = (speed / max(desired_speed, 0.5)) ** 4
        if gap_m is None:
            return max_accel * (1.0 - free_term)

        safe_gap = max(0.5, gap_m)
        s_star = min_gap_m + max(
            0.0,
            speed * time_headway_s
            + (speed * delta_v) / (2.0 * (max_accel * comfortable_decel) ** 0.5),
        )
        accel = max_accel * (1.0 - free_term - (s_star / safe_gap) ** 2)
        return max(-4.5, min(max_accel, accel))

    def step(
        self,
        dt: float,
        ego_x: float | None = None,
        ego_lane: int | None = None,
        ego_speed: float = 0.0,
        ego_length: float = 9.0,
    ) -> List[TrafficVehicle]:
        """Advance all traffic vehicles by `dt` seconds."""
        # Group vehicles per lane to find nearest leader quickly
        by_lane: dict[int, List[TrafficVehicle]] = {i: [] for i in range(self.num_lanes)}
        for v in self.vehicles:
            by_lane[v.lane_id].append(v)

        for lane_id, lane_vehs in by_lane.items():
            lane_vehs.sort(key=lambda veh: veh.x)
            for idx, veh in enumerate(lane_vehs):
                gap_m: float | None = None
                delta_v = 0.0

                # Check next traffic vehicle ahead in the same lane
                if idx + 1 < len(lane_vehs):
                    leader = lane_vehs[idx + 1]
                    gap_m = (leader.x - 0.5 * leader.length) - (veh.x + 0.5 * veh.length)
                    delta_v = veh.speed - leader.speed

                # Also react smoothly if the ego truck is directly ahead in the same lane
                if ego_x is not None and ego_lane == lane_id and ego_x > veh.x:
                    ego_gap = (ego_x - 0.5 * ego_length) - (veh.x + 0.5 * veh.length)
                    if gap_m is None or ego_gap < gap_m:
                        gap_m = ego_gap
                        delta_v = veh.speed - ego_speed

                accel = self._idm_acceleration(
                    speed=veh.speed,
                    desired_speed=veh.desired_speed,
                    gap_m=gap_m,
                    delta_v=delta_v,
                )
                veh.speed = max(0.0, veh.speed + accel * dt)
                veh.x += veh.speed * dt
                veh.y = self.lane_center_y(veh.lane_id)

        return self.vehicles
