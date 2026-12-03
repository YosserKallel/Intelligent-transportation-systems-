"""ROS 2 node simulating surrounding highway traffic and publishing /traffic/vehicles."""

from __future__ import annotations

import rclpy
from rclpy.node import Node

from its_interfaces.msg import TrafficArray, TrafficVehicle as TrafficVehicleMsg, TruckState
from its_truck_sim.core.traffic_sim import HighwayTrafficSimulator


class TrafficSimNode(Node):
    """Steps the IDM highway traffic simulator at 20 Hz and publishes vehicle states."""

    def __init__(self) -> None:
        super().__init__("its_traffic_node")
        self.declare_parameter("dt", 0.05)
        self.declare_parameter("num_lanes", 3)
        self.declare_parameter("lane_width_m", 3.7)

        self.dt = float(self.get_parameter("dt").value)
        num_lanes = int(self.get_parameter("num_lanes").value)
        lane_width = float(self.get_parameter("lane_width_m").value)

        self.sim = HighwayTrafficSimulator(num_lanes=num_lanes, lane_width_m=lane_width)
        self.latest_ego: TruckState | None = None

        self.create_subscription(TruckState, "/truck/state", self._on_ego_state, 10)
        self.pub = self.create_publisher(TrafficArray, "/traffic/vehicles", 10)
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info("TrafficSimNode started.")

    def _on_ego_state(self, msg: TruckState) -> None:
        self.latest_ego = msg

    def _on_timer(self) -> None:
        ego_x = self.latest_ego.x if self.latest_ego else None
        ego_lane = self.latest_ego.lane_id if self.latest_ego else None
        ego_speed = self.latest_ego.speed if self.latest_ego else 0.0

        vehicles = self.sim.step(
            dt=self.dt,
            ego_x=ego_x,
            ego_lane=ego_lane,
            ego_speed=ego_speed,
        )

        out = TrafficArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "map"
        for v in vehicles:
            item = TrafficVehicleMsg()
            item.id = v.id
            item.x = float(v.x)
            item.y = float(v.y)
            item.speed = float(v.speed)
            item.lane_id = int(v.lane_id)
            item.length = float(v.length)
            item.width = float(v.width)
            out.vehicles.append(item)

        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrafficSimNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
