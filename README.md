<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="doc/logo/bitsim_ros2_logo_dark.svg">
    <img src="doc/logo/bitsim_ros2_logo.svg" alt="bitsim_ros2" width="380">
  </picture>
</p>

The ROS 2 bridge of [bitsim](https://github.com/pockerman/bitsim): it runs a bitsim robot
simulation as a ROS 2 simulator. The robot takes velocity commands on `cmd_vel` and publishes its
odometry, TF, sensors and `/clock`. Teleop, rviz and navigation stacks can then drive it as they would a
robot in any other ROS simulator, without any C++ of their own: the launch files map a world with
SLAM Toolbox from the robot's lidar, and navigate it with Nav2.

bitsim itself never depends on ROS; this package depends on bitsim with `find_package(bitsim)`.

The guide on bitsim's documentation site: [ROS 2](https://pockerman.github.io/bitsim_bitrl_docs/bitsim_ros2_guide.html).

## How it works

The bridge, `bitsim_ros2::DiffDriveBridge`, is a robot application of bitsim's runtime
(`bitsim::runtime::DiffDriveApp`), run by a `bitsim::runtime::Runner` like any other:

| Every... | The bridge |
| -------- | ---------- |
| control period (50 Hz) | drives the robot at the latest `cmd_vel`, or stops it when commands stop for `cmd_vel_timeout`; publishes `odom` and the transform `odom -> base_link` |
| sensor read, at the sensor's own rate | publishes the sensor's message |
| tick | publishes `/clock`, handles the node's callbacks |

The simulator node, `bitsim_diff_drive_sim`, builds a world of boxes from a world file, loads a
bitsim robot file, and runs the bridge with a `SimulationClock` paced to real time (or faster, or
as fast as possible). All messages carry the simulation's time, so nodes with `use_sim_time:=true`
follow it.

## Topics

| Topic | Type | From |
| ----- | ---- | ---- |
| `cmd_vel` (in) | `geometry_msgs/Twist`, or `TwistStamped` with `cmd_vel_stamped` | |
| `odom` | `nav_msgs/Odometry` | the wheel encoders' odometry |
| `/tf` | `odom -> base_link` | the odometry |
| `/tf_static` | `base_link -> <sensor>_link` | the robot file |
| `/clock` | `rosgraph_msgs/Clock` | the simulation |
| `<sensor>` | `sensor_msgs/Range` | an `ultrasonic-range` sensor, e.g. `front_sonar` |
| `<sensor>` | `sensor_msgs/Imu` | an `imu` (rates and accelerations, no orientation) |
| `<sensor>` | `sensor_msgs/LaserScan` | a `lidar`, e.g. `lidar` |
| `<sensor>/image_raw` | `sensor_msgs/Image` | a `downward-camera`, e.g. `front_camera/image_raw` |
| `<sensor>` | `std_msgs/Float32MultiArray` | any other sensor, e.g. `line_sensor` |
| `ground_truth/odom` | `nav_msgs/Odometry`, frame `world` | where the robot really is; only a simulation knows |

Sensor topics use the sensor data QoS (best effort). A lidar's scan follows REP 117: a beam that
strikes nothing (bitsim's `max_range`) is `+inf`, one with no valid return (bitsim's 0) is `NaN`;
its angles are in the lidar's own frame, which `/tf_static` turns by the lidar's `yaw`. The sensor's topic is its name in the robot file
in snake case: `FrontSonar` is `front_sonar`, with the frame `front_sonar_link`. `base_link` is the
centre of the axle on the ground (REP 105).

## Build

You need ROS 2 (Jazzy) and bitsim 22 (22.1 or a later 22.x) built with Chrono and OpenCV and installed,
for example to `~/bitsim-install`:

```
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/pockerman/bitsim_ros2.git
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y    # SLAM Toolbox, Nav2, rviz
colcon build --symlink-install --cmake-args -DCMAKE_PREFIX_PATH=~/bitsim-install
colcon test --packages-select bitsim_ros2 && colcon test-result --verbose
```

## Run

```
source install/setup.bash
ros2 launch bitsim_ros2 sim.launch.py                      # the room, with rviz
ros2 launch bitsim_ros2 sim.launch.py world:=track.json    # a line on the floor for the camera
```

and drive it, for example with the keyboard:

```
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Mapping with SLAM Toolbox

```
ros2 launch bitsim_ros2 slam.launch.py                     # map the room; drive it with teleop
ros2 launch bitsim_ros2 slam.launch.py navigation:=true    # and let Nav2 drive while it maps
ros2 run nav2_map_server map_saver_cli -f ~/room           # save the map
```

SLAM Toolbox (online, asynchronous) builds the map from `/lidar` with `config/slam_toolbox.yaml`,
and publishes it and `map -> odom`. With `navigation:=true`, Nav2 plans on the map as it grows: give
it goals with rviz's *2D Goal Pose*.

### Navigating with Nav2

```
ros2 launch bitsim_ros2 navigation.launch.py                          # the room, on maps/room.yaml
ros2 launch bitsim_ros2 navigation.launch.py map:=$HOME/room.yaml     # on a map saved from SLAM
```

Nav2 localises the robot with AMCL, starting where the world starts it, and takes goals from rviz's
*2D Goal Pose* or from `nav2_simple_commander`. `config/nav2.yaml` is Nav2's Jazzy defaults with
this robot's frames, `/lidar`, and its footprint: the chassis and wheels, 0.15 m behind the axle to
0.35 m ahead of it and 0.23 m to each side. `maps/room.yaml` is drawn from the world file, exactly,
by `scripts/world_to_map.py`:

```
scripts/world_to_map.py worlds/room.json maps/room
```

`scripts/check_stack.py` checks the whole stack: with `slam.launch.py` running, that the map has the
room's walls in it; with `navigation.launch.py` running, that Nav2 takes the robot to a goal across
the room, by the simulation's ground truth. CI runs both on Jazzy.

### The robot

The default robot is `robots/bitsim_diff_drive_robot_lidar.json`: bitsim's robot of the same name,
a differential drive robot with sonars, an IMU, a downward camera, a line sensor and a 360 degree
lidar (360 beams, 0.15 to 12 m, 10 Hz), with the lidar mounted 0.28 m above the ground. In bitsim's
own file it sits at 0.235 m, where the beams behind the robot graze the collision spheres of its
own wheels, which Chrono enlarges by a collision envelope, and read about 0.3 m: obstacles inside
the robot that would stop Nav2.

Or run the node alone:

```
ros2 run bitsim_ros2 bitsim_diff_drive_sim --ros-args -p real_time_factor:=2.0 -p robot_file:=/path/to/robot.json
```

### Parameters

| Parameter | Default | |
| --------- | ------- | - |
| `robot_file` | `robots/bitsim_diff_drive_robot_lidar.json` | a bitsim robot file |
| `world_file` | `worlds/room.json` | a world file, see below |
| `real_time_factor` | 1.0 | 2 runs twice as fast as real time; 0 as fast as possible |
| `step_size` | 0.005 | Chrono's step [s] |
| `x`, `y`, `yaw` | the world's start | where the robot starts [m, m, deg] |
| `control_period` | 0.02 | how often the command is applied and the odometry published [s] |
| `cmd_vel_timeout` | 0.5 | stop when no command comes for this long, in simulated time [s] |
| `cmd_vel_stamped` | false | `cmd_vel` is a `TwistStamped` |
| `publish_odom_tf` | true | off when another node, such as an EKF, publishes `odom -> base_link` |
| `odom_frame`, `base_frame` | `odom`, `base_link` | |
| `publish_ground_truth` | true | publish `ground_truth/odom` |

### World files

```json
{
  "floor": {"friction": 0.8, "image": "track.png", "width": 5.6},
  "boxes": [{"name": "crate", "size": [0.5, 0.5, 0.4], "position": [1.5, 0.6, 0.2], "yaw": 30}],
  "start": {"x": 0.0, "y": 0.0, "yaw": 0.0}
}
```

The floor's image, a picture `width` metres wide centred on the origin, is what the camera and the
infrared line sensor see; without one the floor is plain. `worlds/room.json` is a 6 m by 4 m room
with a crate and a pillar; `worlds/track.json` has a line around a stadium on its floor.

## Status and next steps

The bridge drives one differential drive robot and publishes its sensors, its lidar as a
`LaserScan`, odometry, TF and the clock; SLAM Toolbox maps with it and Nav2 navigates it. Next:

- a URDF of the robot from its robot file, for `robot_state_publisher` and the robot model in rviz;
- the other way round: bitsim sensor and actuator backends that read and write ROS topics, so that
  bitsim applications run on any ROS robot.

## Licence

Apache-2.0, see [LICENSE](LICENSE).
