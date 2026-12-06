"""Run bitsim as a ROS 2 simulator, and rviz with it.

    ros2 launch bitsim_ros2 sim.launch.py                      # the room
    ros2 launch bitsim_ros2 sim.launch.py world:=track.json    # the line track
    ros2 launch bitsim_ros2 sim.launch.py rviz:=false robot_file:=/path/to/robot.json
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("bitsim_ros2")
    world = LaunchConfiguration("world")
    robot_file = LaunchConfiguration("robot_file")
    simulator_parameters = [
        PathJoinSubstitution([share, "config", "sim.yaml"]),
        {"world_file": PathJoinSubstitution([share, "worlds", world]), "robot_file": robot_file},
    ]
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="room.json",
                              description="a world file of the package's worlds directory"),
        DeclareLaunchArgument("robot_file", default_value="",
                              description="a bitsim robot file; empty for the package's lidar robot"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="bitsim_ros2",
            executable="bitsim_diff_drive_sim",
            name="bitsim_diff_drive_sim",
            output="screen",
            parameters=simulator_parameters,
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([share, "rviz", "bitsim.rviz"])],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
