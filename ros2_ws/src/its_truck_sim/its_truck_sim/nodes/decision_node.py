"""ROS 2 node deciding highway lane changes based on traffic gaps and speed gain."""

from __future__ import annotations

import rclpy
from rclpy.node import Node

from its_interfaces.msg import LaneDecision as LaneDecisionMsg, TrafficArray, TruckState as TruckStateMsg
from its_truck_sim.core.lane_decision import DecisionConfig, LaneChangeDecisionMaker
from its_truck_sim.core.traffic_sim import TrafficVehicle
from its_truck_sim.core.truck_model import TruckState


class LaneDecisionNode(Node):
    """Evaluates surrounding traffic at 10 Hz and publishes /planning/lane_decision."""

    def __init__(self) -> None:
        super().__init__("its_decision_node")
        self.declare_parameter("cruise_speed_mps", 22.2)
        self.declare_parameter("allow_lane_changes", True)

        cfg = DecisionConfig(
            cruise_speed_mps=float(self.get_parameter("cruise_speed_mps").value),
            allow_lane_changes=bool(self.get_parameter("allow_lane_changes").value),
        )
        self.decision_maker = LaneChangeDecisionMaker(cfg)
        self.latest_ego: TruckState | None = None
        self.latest_traffic: list[TrafficVehicle] = []
        self.start_time = self.get_clock().now().nanoseconds * 1e-9

        self.create_subscription(TruckStateMsg, "/truck/state", self._on_ego, 10)
        self.create_subscription(TrafficArray, "/traffic/vehicles", self._on_traffic, 10)
        self.pub = self.create_publisher(LaneDecisionMsg, "/planning/lane_decision", 10)
        self.create_timer(0.1, self._on_timer)
        self.get_logger().info("LaneDecisionNode started.")

    def _on_ego(self, msg: TruckStateMsg) -> None:
        self.latest_ego = TruckState(
            x=msg.x,
            y=msg.y,
            yaw=msg.yaw,
            speed=msg.speed,
            lane_id=msg.lane_id,
        )

    def _on_traffic(self, msg: TrafficArray) -> None:
        self.latest_traffic = [
            TrafficVehicle(
                id=v.id,
                x=v.x,
                y=v.y,
                speed=v.speed,
                desired_speed=v.speed,
                lane_id=v.lane_id,
                length=v.length,
                width=v.width,
            )
            for v in msg.vehicles
        ]

    def _on_timer(self) -> None:
        if self.latest_ego is None:
            return
        sim_time = (self.get_clock().now().nanoseconds * 1e-9) - self.start_time
        decision = self.decision_maker.decide(self.latest_ego, self.latest_traffic, sim_time)

        out = LaneDecisionMsg()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "map"
        out.target_lane = int(decision.target_lane)
        out.action = int(decision.action)
        out.target_speed = float(decision.target_speed)
        out.reason = decision.reason
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LaneDecisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
