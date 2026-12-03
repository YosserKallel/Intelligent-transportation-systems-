"""Standalone closed-loop autonomous truck simulation runner.

Runs the exact same core traffic, lane-change decision, smooth cubic route
planning, and PID + Pure Pursuit control modules used by the ROS 2 nodes,
without requiring Linux, ROS 2, or CARLA installed.
"""

from __future__ import annotations

import csv
from dataclasses import asdict, dataclass
from pathlib import Path
import sys
from typing import Any, Dict, List, Tuple

PROJECT_ROOT = Path(__file__).resolve().parent.parent
PKG_PATH = PROJECT_ROOT / "ros2_ws" / "src" / "its_truck_sim"
if str(PKG_PATH) not in sys.path:
    sys.path.insert(0, str(PKG_PATH))

from its_truck_sim.core import (  # noqa: E402
    ControllerConfig,
    DecisionConfig,
    HighwayRoutePlanner,
    HighwayTrafficSimulator,
    LaneChangeDecisionMaker,
    PlannerConfig,
    TruckConfig,
    TruckController,
    TruckKinematicModel,
    TruckState,
)


@dataclass
class TelemetryRecord:
    """Single simulation timestep logged for post-run analysis."""

    time_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    speed_mps: float
    target_speed_mps: float
    lane_id: int
    target_lane: int
    decision_reason: str
    throttle: float
    brake: float
    steer: float
    accel_mps2: float
    nearest_front_gap_m: float
    fuel_rate_lps: float


def compute_nearest_front_gap(
    ego: TruckState,
    traffic: list,
    ego_length_m: float,
) -> float:
    """Bumper-to-bumper distance to the closest vehicle ahead in the ego's lane."""
    min_gap = 150.0
    half_ego = 0.5 * ego_length_m
    for v in traffic:
        if v.lane_id == ego.lane_id and v.x > ego.x:
            gap = (v.x - 0.5 * v.length) - (ego.x + half_ego)
            if gap < min_gap:
                min_gap = gap
    return min_gap


def check_collision(
    ego: TruckState,
    traffic: list,
    ego_length_m: float,
    ego_width_m: float,
) -> bool:
    """Axis-aligned bounding-box overlap check between ego truck and traffic."""
    for v in traffic:
        dx = abs(ego.x - v.x)
        dy = abs(ego.y - v.y)
        if dx < 0.5 * (ego_length_m + v.length) and dy < 0.5 * (ego_width_m + v.width):
            return True
    return False


def run_scenario(
    duration_s: float = 55.0,
    dt: float = 0.05,
    allow_lane_changes: bool = True,
    record_frames: bool = False,
) -> Tuple[List[TelemetryRecord], Dict[str, Any], List[Dict[str, Any]]]:
    """Execute one closed-loop highway scenario and return telemetry + summary."""
    truck_cfg = TruckConfig()
    truck_model = TruckKinematicModel(truck_cfg)
    traffic_sim = HighwayTrafficSimulator(
        num_lanes=truck_cfg.num_lanes, lane_width_m=truck_cfg.lane_width_m
    )
    decision_maker = LaneChangeDecisionMaker(
        DecisionConfig(
            num_lanes=truck_cfg.num_lanes,
            cruise_speed_mps=22.2,
            allow_lane_changes=allow_lane_changes,
        )
    )
    planner = HighwayRoutePlanner(
        PlannerConfig(
            lane_width_m=truck_cfg.lane_width_m,
            num_lanes=truck_cfg.num_lanes,
            max_speed_mps=22.2,
        )
    )
    controller = TruckController(
        ControllerConfig(
            wheelbase_m=truck_cfg.wheelbase_m,
            max_steer_rad=truck_cfg.max_steer_rad,
        )
    )

    ego = TruckState(
        x=0.0,
        y=truck_model.lane_center_y(0),
        yaw=0.0,
        speed=19.0,
        lane_id=0,
    )

    records: List[TelemetryRecord] = []
    frames: List[Dict[str, Any]] = []
    collisions = 0
    lane_changes = 0
    prev_lane = ego.lane_id
    total_fuel_l = 0.0

    steps = int(duration_s / dt)
    for step_idx in range(steps):
        sim_time = step_idx * dt
        traffic = traffic_sim.vehicles

        decision = decision_maker.decide(ego, traffic, sim_time)
        waypoints = planner.plan(
            ego_x=ego.x,
            ego_y=ego.y,
            ego_speed=ego.speed,
            target_lane=decision.target_lane,
            desired_speed=decision.target_speed,
            traffic=traffic,
        )
        cmd = controller.compute_control(ego, waypoints, dt)

        front_gap = compute_nearest_front_gap(ego, traffic, truck_cfg.length_m)
        records.append(
            TelemetryRecord(
                time_s=round(sim_time, 3),
                x_m=ego.x,
                y_m=ego.y,
                yaw_rad=ego.yaw,
                speed_mps=ego.speed,
                target_speed_mps=waypoints[0].target_speed if waypoints else 0.0,
                lane_id=ego.lane_id,
                target_lane=decision.target_lane,
                decision_reason=decision.reason,
                throttle=cmd.throttle,
                brake=cmd.brake,
                steer=cmd.steer,
                accel_mps2=ego.acceleration,
                nearest_front_gap_m=front_gap,
                fuel_rate_lps=ego.fuel_rate_lps,
            )
        )

        if record_frames and step_idx % 4 == 0:
            frames.append(
                {
                    "time_s": sim_time,
                    "ego": {
                        "x": ego.x,
                        "y": ego.y,
                        "yaw": ego.yaw,
                        "speed": ego.speed,
                        "lane_id": ego.lane_id,
                        "target_lane": decision.target_lane,
                        "reason": decision.reason,
                        "front_gap": front_gap,
                    },
                    "waypoints": [(wp.x, wp.y) for wp in waypoints[:22]],
                    "traffic": [
                        {
                            "id": v.id,
                            "x": v.x,
                            "y": v.y,
                            "speed": v.speed,
                            "length": v.length,
                            "width": v.width,
                            "type": v.vehicle_type,
                        }
                        for v in traffic
                    ],
                }
            )

        # Advance ego and traffic simultaneously
        ego = truck_model.step(ego, cmd.throttle, cmd.brake, cmd.steer, dt)
        traffic_sim.step(
            dt=dt,
            ego_x=ego.x,
            ego_lane=ego.lane_id,
            ego_speed=ego.speed,
            ego_length=truck_cfg.length_m,
        )

        total_fuel_l += ego.fuel_rate_lps * dt
        if ego.lane_id != prev_lane:
            lane_changes += 1
            prev_lane = ego.lane_id
        if check_collision(ego, traffic_sim.vehicles, truck_cfg.length_m, truck_cfg.width_m):
            collisions += 1

    avg_speed_kmh = (sum(r.speed_mps for r in records) / len(records)) * 3.6
    distance_m = records[-1].x_m - records[0].x_m
    min_gap_m = min(r.nearest_front_gap_m for r in records)
    fuel_l_per_100km = (total_fuel_l / max(distance_m / 1000.0, 1e-3)) * 100.0

    summary = {
        "mode": "Autonomous Lane-Change" if allow_lane_changes else "Baseline Keep-Lane",
        "duration_s": duration_s,
        "distance_m": round(distance_m, 1),
        "avg_speed_kmh": round(avg_speed_kmh, 2),
        "lane_changes": lane_changes,
        "min_front_gap_m": round(min_gap_m, 2),
        "collisions": collisions,
        "total_fuel_l": round(total_fuel_l, 4),
        "fuel_l_per_100km": round(fuel_l_per_100km, 2),
    }
    return records, summary, frames


def save_telemetry_csv(records: List[TelemetryRecord], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(asdict(records[0]).keys())
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for rec in records:
            writer.writerow(asdict(rec))


def main() -> None:
    out_dir = PROJECT_ROOT / "outputs"
    out_dir.mkdir(parents=True, exist_ok=True)

    auto_records, auto_summary, _ = run_scenario(allow_lane_changes=True)
    base_records, base_summary, _ = run_scenario(allow_lane_changes=False)

    save_telemetry_csv(auto_records, out_dir / "telemetry_autonomous.csv")
    save_telemetry_csv(base_records, out_dir / "telemetry_baseline.csv")

    print("\n=== Autonomous Truck Highway Simulation Summary ===")
    header = f"{'Metric':<24} | {'Baseline Keep-Lane':>20} | {'Autonomous Planner':>20}"
    print(header)
    print("-" * len(header))
    rows = [
        ("Distance covered (m)", base_summary["distance_m"], auto_summary["distance_m"]),
        ("Average speed (km/h)", base_summary["avg_speed_kmh"], auto_summary["avg_speed_kmh"]),
        ("Lane changes", base_summary["lane_changes"], auto_summary["lane_changes"]),
        ("Min front gap (m)", base_summary["min_front_gap_m"], auto_summary["min_front_gap_m"]),
        ("Collisions", base_summary["collisions"], auto_summary["collisions"]),
        ("Est. fuel (L/100km)", base_summary["fuel_l_per_100km"], auto_summary["fuel_l_per_100km"]),
    ]
    for label, b_val, a_val in rows:
        print(f"{label:<24} | {str(b_val):>20} | {str(a_val):>20}")
    print(f"\nTelemetry saved to: {out_dir}")


if __name__ == "__main__":
    main()
