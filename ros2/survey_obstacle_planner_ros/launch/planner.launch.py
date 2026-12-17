"""Launch file for the Survey Obstacle Planner ROS 2 node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("frame_id", default_value="map"),
            DeclareLaunchArgument("default_clearance", default_value="2.0"),
            DeclareLaunchArgument("default_altitude", default_value="30.0"),
            DeclareLaunchArgument("auto_optimize", default_value="false"),
            Node(
                package="survey_obstacle_planner_ros",
                executable="planner_node",
                name="survey_obstacle_planner",
                output="screen",
                parameters=[
                    {
                        "frame_id": LaunchConfiguration("frame_id"),
                        "default_clearance": LaunchConfiguration("default_clearance"),
                        "default_altitude": LaunchConfiguration("default_altitude"),
                        "auto_optimize": LaunchConfiguration("auto_optimize"),
                    }
                ],
            ),
        ]
    )
