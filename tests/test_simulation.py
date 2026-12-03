"""Unit and integration tests for the Autonomous Truck Simulation."""

from __future__ import annotations

from pathlib import Path
import sys
import unittest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
PKG_PATH = PROJECT_ROOT / "ros2_ws" / "src" / "its_truck_sim"
for p in (PROJECT_ROOT, PKG_PATH):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from its_truck_sim.core import (  # noqa: E402
    HighwayRoutePlanner,
    HighwayTrafficSimulator,
    LaneChangeDecisionMaker,
    TrafficVehicle,
    TruckController,
    TruckKinematicModel,
    TruckState,
)
from simulation.run_simulation import run_scenario  # noqa: E402


class TestAutonomousTruckSimulation(unittest.TestCase):
    def test_truck_kinematics_accelerates_and_stays_in_bounds(self) -> None:
        model = TruckKinematicModel()
        state = TruckState(x=0.0, y=model.lane_center_y(0), yaw=0.0, speed=10.0, lane_id=0)
        for _ in range(20):
            state = model.step(state, throttle=0.8, brake=0.0, steer=0.0, dt=0.05)
        self.assertGreater(state.speed, 10.5)
        self.assertGreater(state.x, 10.0)
        self.assertAlmostEqual(state.y, model.lane_center_y(0), places=3)
        self.assertGreater(state.fuel_rate_lps, 0.0)

    def test_traffic_idm_slows_behind_slower_leader(self) -> None:
        vehicles = [
            TrafficVehicle(id=1, x=0.0, y=1.85, speed=22.0, desired_speed=22.0, lane_id=0),
            TrafficVehicle(id=2, x=22.0, y=1.85, speed=12.0, desired_speed=12.0, lane_id=0),
        ]
        sim = HighwayTrafficSimulator(vehicles=vehicles)
        initial_follower_speed = vehicles[0].speed
        for _ in range(40):
            sim.step(dt=0.05)
        self.assertLess(sim.vehicles[0].speed, initial_follower_speed - 2.0)
        self.assertLess(sim.vehicles[0].x, sim.vehicles[1].x)

    def test_lane_decision_refuses_unsafe_overtake(self) -> None:
        dm = LaneChangeDecisionMaker()
        ego = TruckState(x=100.0, y=1.85, yaw=0.0, speed=20.0, lane_id=0)
        # Slow truck ahead in lane 0, fast car right next to/behind ego in lane 1
        traffic = [
            TrafficVehicle(id=1, x=135.0, y=1.85, speed=13.0, desired_speed=13.0, lane_id=0, length=8.5),
            TrafficVehicle(id=2, x=92.0, y=5.55, speed=26.0, desired_speed=26.0, lane_id=1, length=4.6),
        ]
        self.assertFalse(dm.is_lane_safe(ego, candidate_lane=1, traffic=traffic))
        decision = dm.decide(ego, traffic, sim_time=10.0)
        self.assertEqual(decision.target_lane, 0)

    def test_lane_decision_overtakes_when_adjacent_lane_is_clear(self) -> None:
        dm = LaneChangeDecisionMaker()
        ego = TruckState(x=100.0, y=1.85, yaw=0.0, speed=20.0, lane_id=0)
        traffic = [
            TrafficVehicle(id=1, x=140.0, y=1.85, speed=13.0, desired_speed=13.0, lane_id=0, length=8.5),
        ]
        decision = dm.decide(ego, traffic, sim_time=10.0)
        self.assertEqual(decision.target_lane, 1)
        self.assertEqual(decision.action, 1)

    def test_route_planner_smooth_lane_change_endpoints(self) -> None:
        planner = HighwayRoutePlanner()
        waypoints = planner.plan(
            ego_x=0.0,
            ego_y=planner.lane_center_y(0),
            ego_speed=20.0,
            target_lane=1,
            desired_speed=22.0,
            traffic=[],
        )
        self.assertGreater(len(waypoints), 10)
        self.assertAlmostEqual(waypoints[-1].y, planner.lane_center_y(1), places=2)
        # Monotonic smooth lateral transition from lane 0 to lane 1
        ys = [wp.y for wp in waypoints]
        self.assertTrue(all(ys[i] <= ys[i + 1] + 1e-6 for i in range(len(ys) - 1)))

    def test_controller_tracks_speed_and_steers_toward_target(self) -> None:
        planner = HighwayRoutePlanner()
        controller = TruckController()
        ego = TruckState(x=0.0, y=planner.lane_center_y(0), yaw=0.0, speed=15.0, lane_id=0)
        wps = planner.plan(0.0, ego.y, ego.speed, target_lane=1, desired_speed=22.0, traffic=[])
        cmd = controller.compute_control(ego, wps, dt=0.05)
        self.assertGreater(cmd.throttle, 0.0)
        self.assertEqual(cmd.brake, 0.0)
        self.assertGreater(cmd.steer, 0.0)  # Steering left toward lane 1

    def test_closed_loop_simulation_is_collision_free_and_outperforms_baseline(self) -> None:
        _, auto_summary, _ = run_scenario(duration_s=55.0, dt=0.05, allow_lane_changes=True)
        _, base_summary, _ = run_scenario(duration_s=55.0, dt=0.05, allow_lane_changes=False)

        self.assertEqual(auto_summary["collisions"], 0)
        self.assertEqual(base_summary["collisions"], 0)
        self.assertGreater(auto_summary["lane_changes"], 0)
        self.assertGreater(auto_summary["avg_speed_kmh"], base_summary["avg_speed_kmh"])
        self.assertGreater(auto_summary["min_front_gap_m"], 15.0)


if __name__ == "__main__":
    unittest.main()
