"""Navigate with Nav2 on a saved map while bitsim simulates the lidar robot.

    ros2 launch bitsim_ros2 navigation.launch.py                          # the room, on maps/room.yaml
    ros2 launch bitsim_ros2 navigation.launch.py map:=/home/me/room.yaml  # a map saved from SLAM

AMCL localises the robot on the map, starting where the world starts it; give Nav2 goals with
rviz's "2D Goal Pose", or with nav2_simple_commander. maps/room.yaml was drawn from
worlds/room.json by scripts/world_to_map.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("bitsim_ros2")
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "sim.launch.py"])),
        launch_arguments={"world": LaunchConfiguration("world"), "rviz": "false"}.items(),
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"])),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "use_sim_time": "true",
            "params_file": PathJoinSubstitution([share, "config", "nav2.yaml"]),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="room.json",
                              description="a world file of the package's worlds directory"),
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution([share, "maps", "room.yaml"]),
                              description="the map to navigate on, a map_server YAML file"),
        DeclareLaunchArgument("rviz", default_value="true"),
        simulator,
        nav2,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([share, "rviz", "navigation.rviz"])],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
