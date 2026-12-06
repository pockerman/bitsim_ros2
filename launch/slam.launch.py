"""Map a world with SLAM Toolbox while bitsim simulates the lidar robot in it.

    ros2 launch bitsim_ros2 slam.launch.py                      # map the room; drive with teleop
    ros2 launch bitsim_ros2 slam.launch.py navigation:=true     # and navigate while mapping
    ros2 run nav2_map_server map_saver_cli -f ~/room            # save the map, from another shell

Drive the robot with, for example,
ros2 run teleop_twist_keyboard teleop_twist_keyboard. With navigation:=true, Nav2 plans on the map
as it grows: give it goals with rviz's "2D Goal Pose".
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
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
        launch_arguments={
            "use_sim_time": "true",
            "slam_params_file": PathJoinSubstitution([share, "config", "slam_toolbox.yaml"]),
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": PathJoinSubstitution([share, "config", "nav2.yaml"]),
        }.items(),
        condition=IfCondition(LaunchConfiguration("navigation")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="room.json",
                              description="a world file of the package's worlds directory"),
        DeclareLaunchArgument("navigation", default_value="false",
                              description="run Nav2 on the map as SLAM Toolbox builds it"),
        DeclareLaunchArgument("rviz", default_value="true"),
        simulator,
        slam,
        navigation,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([share, "rviz", "navigation.rviz"])],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
