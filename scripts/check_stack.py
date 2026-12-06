#!/usr/bin/env python3
"""End-to-end checks of bitsim_ros2 with SLAM Toolbox and Nav2, for CI and by hand.

    ros2 launch bitsim_ros2 navigation.launch.py rviz:=false &   then   scripts/check_stack.py navigation
    ros2 launch bitsim_ros2 slam.launch.py rviz:=false &         then   scripts/check_stack.py slam

navigation: waits for Nav2, sends a goal across the room, and checks that the robot got there by
the simulation's ground truth, not only by AMCL's estimate. slam: waits for SLAM Toolbox's map and
checks that it has the walls of the room in it. Exits with 0 on success.
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def wait_for(node, predicate, timeout, what):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if predicate():
            return
    sys.exit(f"FAIL: no {what} within {timeout:.0f} s")


def check_navigation(goal_x=2.2, goal_y=-1.2, tolerance=0.35):
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

    navigator = BasicNavigator()
    truth = {}
    navigator.create_subscription(Odometry, "ground_truth/odom",
                                  lambda m: truth.update(p=m.pose.pose.position), 10)
    navigator.waitUntilNav2Active()  # AMCL, with its initial pose from the parameters

    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.header.stamp = navigator.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y = goal_x, goal_y
    goal.pose.orientation.w = 1.0
    print(f"goal ({goal_x}, {goal_y}) in the map")
    navigator.goToPose(goal)
    end = time.monotonic() + 180.0
    while not navigator.isTaskComplete():
        if time.monotonic() > end:
            navigator.cancelTask()
            sys.exit("FAIL: Nav2 did not finish within 180 s")
        rclpy.spin_once(navigator, timeout_sec=0.5)
    result = navigator.getResult()
    wait_for(navigator, lambda: "p" in truth, 10.0, "ground truth")
    p = truth["p"]
    error = math.hypot(p.x - goal_x, p.y - goal_y)
    print(f"Nav2: {result}; the robot is really at ({p.x:.2f}, {p.y:.2f}), {error:.2f} m from the goal")
    if result != TaskResult.SUCCEEDED:
        sys.exit("FAIL: Nav2 did not reach the goal")
    if error > tolerance:
        sys.exit(f"FAIL: the robot is {error:.2f} m from the goal, more than {tolerance} m")
    print("navigation: OK")


def check_slam(min_occupied=200, timeout=90.0):
    node = rclpy.create_node("bitsim_slam_check")
    maps = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, "map", maps.append, qos)

    def walls_mapped():
        if not maps:
            return False
        return sum(1 for c in maps[-1].data if c >= 65) >= min_occupied

    wait_for(node, walls_mapped, timeout, f"map with {min_occupied} occupied cells")
    m = maps[-1]
    occupied = sum(1 for c in m.data if c >= 65)
    free = sum(1 for c in m.data if 0 <= c < 25)
    print(f"map {m.info.width} x {m.info.height} cells of {m.info.resolution:.2f} m: "
          f"{occupied} occupied, {free} free")
    print("slam: OK")


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("navigation", "slam"):
        sys.exit(__doc__)
    rclpy.init()
    try:
        check_navigation() if sys.argv[1] == "navigation" else check_slam()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
