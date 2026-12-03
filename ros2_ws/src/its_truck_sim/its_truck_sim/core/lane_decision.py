"""Interpretable lane-change decision module for an autonomous highway truck."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Tuple

from .traffic_sim import TrafficVehicle
from .truck_model import TruckState


@dataclass
class DecisionConfig:
    """Safety and utility thresholds for highway lane-change decisions."""

    num_lanes: int = 3
    preferred_lane: int = 0  # Rightmost lane for trucks unless overtaking
    cruise_speed_mps: float = 22.2  # ~80 km/h
    ego_length_m: float = 9.0
    front_safe_gap_m: float = 26.0
    rear_safe_gap_m: float = 22.0
    rear_time_gap_s: float = 1.6
    overtake_trigger_gap_m: float = 68.0
    speed_gain_threshold_mps: float = 2.0
    cooldown_s: float = 5.5
    allow_lane_changes: bool = True


@dataclass
class LaneDecision:
    """Selected target lane, action direction, reference speed, and explanation."""

    target_lane: int
    action: int  # -1 = shift right, 0 = keep lane, +1 = shift left
    target_speed: float
    reason: str


class LaneChangeDecisionMaker:
    """Rule-based lane-change planner inspired by MOBIL safety/incentive criteria."""

    def __init__(self, config: DecisionConfig | None = None) -> None:
        self.config = config or DecisionConfig()
        self.active_target_lane: int = self.config.preferred_lane
        self.last_change_time: float = -100.0

    def _lane_neighbors(
        self,
        ego: TruckState,
        lane_id: int,
        traffic: Iterable[TrafficVehicle],
    ) -> Tuple[TrafficVehicle | None, float, TrafficVehicle | None, float]:
        """Find nearest front and rear vehicles and bumper-to-bumper gaps in `lane_id`."""
        front_veh = None
        front_gap = float("inf")
        rear_veh = None
        rear_gap = float("inf")

        half_ego = 0.5 * self.config.ego_length_m
        for v in traffic:
            if v.lane_id != lane_id:
                continue
            half_v = 0.5 * v.length
            if v.x >= ego.x:
                gap = (v.x - half_v) - (ego.x + half_ego)
                if gap < front_gap:
                    front_gap = gap
                    front_veh = v
            else:
                gap = (ego.x - half_ego) - (v.x + half_v)
                if gap < rear_gap:
                    rear_gap = gap
                    rear_veh = v

        return front_veh, front_gap, rear_veh, rear_gap

    def is_lane_safe(
        self,
        ego: TruckState,
        candidate_lane: int,
        traffic: Iterable[TrafficVehicle],
    ) -> bool:
        """Verify that front and rear safety margins are satisfied in `candidate_lane`."""
        if candidate_lane < 0 or candidate_lane >= self.config.num_lanes:
            return False

        front_veh, front_gap, rear_veh, rear_gap = self._lane_neighbors(
            ego, candidate_lane, traffic
        )

        # Check front clearance (extra buffer if the vehicle ahead is slower)
        required_front = self.config.front_safe_gap_m
        if front_veh is not None and ego.speed > front_veh.speed:
            required_front += (ego.speed - front_veh.speed) * 2.0
        if front_gap < required_front:
            return False

        # Check rear clearance (extra buffer if approaching car behind is faster)
        required_rear = self.config.rear_safe_gap_m
        if rear_veh is not None and rear_veh.speed > ego.speed:
            required_rear += (rear_veh.speed - ego.speed) * self.config.rear_time_gap_s + 8.0
        if rear_gap < required_rear:
            return False

        return True

    def _lane_free_speed(
        self,
        ego: TruckState,
        lane_id: int,
        traffic: Iterable[TrafficVehicle],
    ) -> float:
        """Estimate achievable speed in `lane_id` over the lookahead horizon."""
        front_veh, front_gap, _, _ = self._lane_neighbors(ego, lane_id, traffic)
        if front_veh is None or front_gap > self.config.overtake_trigger_gap_m * 1.4:
            return self.config.cruise_speed_mps
        return min(self.config.cruise_speed_mps, front_veh.speed)

    def decide(
        self,
        ego: TruckState,
        traffic: Iterable[TrafficVehicle],
        sim_time: float,
    ) -> LaneDecision:
        """Select the target lane and desired cruising speed at `sim_time`."""
        traffic_list = list(traffic)

        if not self.config.allow_lane_changes:
            return LaneDecision(
                target_lane=ego.lane_id,
                action=0,
                target_speed=self.config.cruise_speed_mps,
                reason="baseline_keep_lane",
            )

        # Finish an already-started lane change before considering a new maneuver
        if self.active_target_lane != ego.lane_id:
            action = 1 if self.active_target_lane > ego.lane_id else -1
            return LaneDecision(
                target_lane=self.active_target_lane,
                action=action,
                target_speed=self.config.cruise_speed_mps,
                reason="completing_lane_change",
            )

        if (sim_time - self.last_change_time) < self.config.cooldown_s:
            return LaneDecision(
                target_lane=ego.lane_id,
                action=0,
                target_speed=self.config.cruise_speed_mps,
                reason="cooldown_keep_lane",
            )

        front_veh, front_gap, _, _ = self._lane_neighbors(ego, ego.lane_id, traffic_list)
        current_achievable = self._lane_free_speed(ego, ego.lane_id, traffic_list)

        # 1) Overtake if blocked by a slower vehicle within trigger distance
        is_blocked = (
            front_veh is not None
            and front_gap < self.config.overtake_trigger_gap_m
            and front_veh.speed < self.config.cruise_speed_mps - self.config.speed_gain_threshold_mps
        )

        if is_blocked:
            # Prefer passing on the left (higher lane index), fallback to right
            for candidate in (ego.lane_id + 1, ego.lane_id - 1):
                if not self.is_lane_safe(ego, candidate, traffic_list):
                    continue
                cand_speed = self._lane_free_speed(ego, candidate, traffic_list)
                if cand_speed >= current_achievable + self.config.speed_gain_threshold_mps:
                    self.active_target_lane = candidate
                    self.last_change_time = sim_time
                    action = 1 if candidate > ego.lane_id else -1
                    return LaneDecision(
                        target_lane=candidate,
                        action=action,
                        target_speed=self.config.cruise_speed_mps,
                        reason=f"overtake_slow_vehicle_to_lane_{candidate}",
                    )

        # 2) Return toward preferred truck lane (rightmost) when safe and clear
        if ego.lane_id > self.config.preferred_lane:
            right_lane = ego.lane_id - 1
            if self.is_lane_safe(ego, right_lane, traffic_list):
                right_speed = self._lane_free_speed(ego, right_lane, traffic_list)
                if right_speed >= self.config.cruise_speed_mps - 1.0:
                    self.active_target_lane = right_lane
                    self.last_change_time = sim_time
                    return LaneDecision(
                        target_lane=right_lane,
                        action=-1,
                        target_speed=self.config.cruise_speed_mps,
                        reason=f"return_to_preferred_lane_{right_lane}",
                    )

        return LaneDecision(
            target_lane=ego.lane_id,
            action=0,
            target_speed=self.config.cruise_speed_mps,
            reason="keep_lane",
        )
