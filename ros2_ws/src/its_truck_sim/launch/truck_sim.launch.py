"""Launch the full autonomous truck ROS 2 pipeline (C++ planner + Python nodes)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    use_carla = LaunchConfiguration("use_carla")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_carla",
            default_value="true",
            description="Launch the CARLA simulator bridge node.",
        ),
        Node(
            package="its_truck_sim",
            executable="traffic_node",
            name="its_traffic_node",
            output="screen",
        ),
        Node(
            package="its_truck_sim",
            executable="decision_node",
            name="its_decision_node",
            output="screen",
        ),
        Node(
            package="its_route_planner",
            executable="route_planner_node",
            name="its_route_planner_node",
            output="screen",
        ),
        Node(
            package="its_truck_sim",
            executable="controller_node",
            name="its_controller_node",
            output="screen",
        ),
        Node(
            package="its_truck_sim",
            executable="carla_bridge_node",
            name="its_carla_bridge_node",
            output="screen",
            condition=IfCondition(use_carla),
        ),
    ])
