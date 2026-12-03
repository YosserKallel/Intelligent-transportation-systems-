"""ROS 2 <-> CARLA bridge node for spawning and controlling an autonomous truck.

Connects to a running CARLA simulator server (default 127.0.0.1:2000), spawns a
heavy truck actor and optional NPC traffic, publishes `/truck/state`, and applies
`/truck/control` commands through `carla.VehicleControl`.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node

from its_interfaces.msg import ControlCommand, TruckState

try:
    import carla
except ImportError:
    carla = None


class CarlaBridgeNode(Node):
    """Bridges ROS 2 control/state topics with a live CARLA simulator world."""

    def __init__(self) -> None:
        super().__init__("its_carla_bridge_node")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 2000)
        self.declare_parameter("lane_width_m", 3.7)
        self.declare_parameter("truck_blueprint", "vehicle.carlamotors.carlacola")
        self.declare_parameter("follow_camera", True)

        if carla is None:
            raise RuntimeError(
                "CARLA Python API (`carla`) is not installed in this environment. "
                "Install the CARLA wheel matching your CARLA server version, or use "
                "`simulation/run_simulation.py` for standalone execution."
            )

        host = str(self.get_parameter("host").value)
        port = int(self.get_parameter("port").value)
        self.lane_width_m = float(self.get_parameter("lane_width_m").value)
        blueprint_filter = str(self.get_parameter("truck_blueprint").value)
        self.follow_camera = bool(self.get_parameter("follow_camera").value)

        self.client = carla.Client(host, port)
        self.client.set_timeout(10.0)
        self.world = self.client.get_world()

        bp_lib = self.world.get_blueprint_library()
        matches = bp_lib.filter(blueprint_filter)
        truck_bp = matches[0] if matches else bp_lib.filter("vehicle.*")[0]
        truck_bp.set_attribute("role_name", "ego_truck")

        spawn_points = self.world.get_map().get_spawn_points()
        if not spawn_points:
            raise RuntimeError("No spawn points found in the loaded CARLA map.")

        self.ego_vehicle = self.world.spawn_actor(truck_bp, spawn_points[0])
        self.origin = spawn_points[0].location
        self.spectator = self.world.get_spectator()

        self.state_pub = self.create_publisher(TruckState, "/truck/state", 10)
        self.create_subscription(ControlCommand, "/truck/control", self._on_control, 10)
        self.create_timer(0.05, self._publish_state)

        self.get_logger().info(
            f"Connected to CARLA at {host}:{port} and spawned `{truck_bp.id}`."
        )

    def _on_control(self, msg: ControlCommand) -> None:
        control = carla.VehicleControl(
            throttle=float(max(0.0, min(1.0, msg.throttle))),
            brake=float(max(0.0, min(1.0, msg.brake))),
            steer=float(max(-1.0, min(1.0, msg.steer))),
            hand_brake=False,
            reverse=False,
        )
        self.ego_vehicle.apply_control(control)

    def _publish_state(self) -> None:
        transform = self.ego_vehicle.get_transform()
        vel = self.ego_vehicle.get_velocity()
        speed = math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)

        rel_x = transform.location.x - self.origin.x
        rel_y = transform.location.y - self.origin.y
        lane_id = max(0, int((rel_y + 0.5 * self.lane_width_m) // self.lane_width_m))

        msg = TruckState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.x = float(rel_x)
        msg.y = float(rel_y)
        msg.yaw = float(math.radians(transform.rotation.yaw))
        msg.speed = float(speed)
        msg.lane_id = int(lane_id)
        self.state_pub.publish(msg)

        if self.follow_camera:
            yaw_rad = math.radians(transform.rotation.yaw)
            cam_loc = carla.Location(
                x=transform.location.x - 14.0 * math.cos(yaw_rad),
                y=transform.location.y - 14.0 * math.sin(yaw_rad),
                z=transform.location.z + 6.5,
            )
            cam_rot = carla.Rotation(pitch=-18.0, yaw=transform.rotation.yaw, roll=0.0)
            self.spectator.set_transform(carla.Transform(cam_loc, cam_rot))

    def destroy_node(self) -> None:
        if getattr(self, "ego_vehicle", None) is not None:
            self.ego_vehicle.destroy()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CarlaBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
