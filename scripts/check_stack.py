#!/usr/bin/env python3
"""End-to-end checks of bitsim_ros2 with SLAM Toolbox and Nav2, for CI and by hand.

    ros2 launch bitsim_ros2 navigation.launch.py rviz:=false &   then   scripts/check_stack.py navigation
    ros2 launch bitsim_ros2 slam.launch.py rviz:=false &         then   scripts/check_stack.py slam

navigation: waits for Nav2, sends a goal across the room, and checks that the robot got there by
the simulation's ground truth, not only by AMCL's estimate. slam: drives the robot round a small
circle and checks that SLAM Toolbox's map gets the walls of the room in it. Exits with 0 on success.
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data


def wait_for(node, predicate, timeout, what, progress=None):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if predicate():
            return
    sys.exit(f"FAIL: no {what} within {timeout:.0f} s" + (f" ({progress()})" if progress else ""))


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


def check_slam(min_occupied=200, timeout=90.0, speed=0.25, turn_rate=0.35):
    # SLAM Toolbox adds a scan to the map only after the robot has travelled far enough
    # (minimum_travel_distance: it does not count turning on the spot), and marks a cell occupied
    # only once min_pass_through scans have seen it. So the robot drives round a circle, of
    # speed / turn_rate = 0.7 m radius from the start, well clear of the room's walls
    node = rclpy.create_node("bitsim_slam_check")
    maps = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, "map", maps.append, qos)
    # what went wrong, if the map has too few walls: how far the robot drove, how many scans came,
    # and how many of their beams were finite
    driven = {"p": None, "total": 0.0}
    scans = {"n": 0, "finite": 0, "beams": 0}

    def on_truth(m):
        p = (m.pose.pose.position.x, m.pose.pose.position.y)
        if driven["p"] is not None:
            driven["total"] += math.dist(p, driven["p"])
        driven["p"] = p

    def on_scan(m):
        scans["n"] += 1
        scans["beams"] += len(m.ranges)
        scans["finite"] += sum(1 for r in m.ranges if math.isfinite(r))

    node.create_subscription(Odometry, "ground_truth/odom", on_truth, 10)
    node.create_subscription(LaserScan, "lidar", on_scan, qos_profile_sensor_data)
    cmd_vel = node.create_publisher(Twist, "cmd_vel", 10)
    circle = Twist()
    circle.linear.x = speed
    circle.angular.z = turn_rate
    node.create_timer(0.1, lambda: cmd_vel.publish(circle))  # within the bridge's cmd_vel_timeout

    def occupied(m):
        return sum(1 for c in m.data if c >= 65)

    def walls_mapped():
        return bool(maps) and occupied(maps[-1]) >= min_occupied

    def save_last_map(path="slam_map.pgm"):
        # the last map as an image, to see what went wrong: white free, black occupied, grey unknown
        if not maps:
            return
        m = maps[-1]
        w, h = m.info.width, m.info.height
        shade = {-1: 205}
        rows = [bytes(shade.get(c, 255 - int(2.55 * c)) for c in m.data[r * w:(r + 1) * w])
                for r in reversed(range(h))]
        with open(path, "wb") as f:
            f.write(f"P5\n{w} {h}\n255\n".encode() + b"".join(rows))
        print(f"saved the last map to {path}")

    try:
        wait_for(node, walls_mapped, timeout, f"map with {min_occupied} occupied cells",
                 lambda: f"{len(maps)} maps received, the last with "
                         f"{occupied(maps[-1]) if maps else 0} occupied cells; the robot drove "
                         f"{driven['total']:.1f} m; {scans['n']} scans, "
                         f"{scans['finite']} of their {scans['beams']} beams finite")
    except SystemExit:
        save_last_map()
        raise
    finally:
        cmd_vel.publish(Twist())
    m = maps[-1]
    free = sum(1 for c in m.data if 0 <= c < 25)
    print(f"map {m.info.width} x {m.info.height} cells of {m.info.resolution:.2f} m: "
          f"{occupied(m)} occupied, {free} free")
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
