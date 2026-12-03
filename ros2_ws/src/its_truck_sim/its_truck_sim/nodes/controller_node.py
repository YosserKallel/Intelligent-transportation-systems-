"""ROS 2 vehicle controller node (longitudinal PID + lateral Pure Pursuit)."""

from __future__ import annotations

import rclpy
from rclpy.node import Node

from its_interfaces.msg import ControlCommand as ControlCommandMsg, PlannedRoute, TruckState as TruckStateMsg
from its_truck_sim.core.pid_controller import ControllerConfig, TruckController
from its_truck_sim.core.route_planner import Waypoint
from its_truck_sim.core.truck_model import TruckState


class ControllerNode(Node):
    """Tracks planned waypoints at 20 Hz and publishes /truck/control commands."""

    def __init__(self) -> None:
        super().__init__("its_controller_node")
        self.declare_parameter("dt", 0.05)
        self.dt = float(self.get_parameter("dt").value)

        self.controller = TruckController(ControllerConfig())
        self.latest_ego: TruckState | None = None
        self.latest_waypoints: list[Waypoint] = []

        self.create_subscription(TruckStateMsg, "/truck/state", self._on_ego, 10)
        self.create_subscription(PlannedRoute, "/planning/route", self._on_route, 10)
        self.pub = self.create_publisher(ControlCommandMsg, "/truck/control", 10)
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info("ControllerNode started.")

    def _on_ego(self, msg: TruckStateMsg) -> None:
        self.latest_ego = TruckState(
            x=msg.x,
            y=msg.y,
            yaw=msg.yaw,
            speed=msg.speed,
            lane_id=msg.lane_id,
        )

    def _on_route(self, msg: PlannedRoute) -> None:
        self.latest_waypoints = [
            Waypoint(x=wp.x, y=wp.y, target_speed=wp.target_speed)
            for wp in msg.waypoints
        ]

    def _on_timer(self) -> None:
        if self.latest_ego is None or not self.latest_waypoints:
            return
        cmd = self.controller.compute_control(self.latest_ego, self.latest_waypoints, self.dt)

        out = ControlCommandMsg()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"
        out.throttle = float(cmd.throttle)
        out.brake = float(cmd.brake)
        out.steer = float(cmd.steer)
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
