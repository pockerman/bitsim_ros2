// bitsim as a ROS 2 simulator: a differential drive robot of bitsim in a world of boxes, simulated
// with Chrono, connected to ROS 2 by a DiffDriveBridge. It takes velocity commands on cmd_vel and
// publishes odom, TF, its sensors (the lidar as a LaserScan) and /clock, so that teleop, rviz and
// navigation stacks drive it like a robot in any other ROS simulator.
//
// Parameters:
//   robot_file         the robot; empty, the default, for robots/bitsim_diff_drive_robot_lidar.json
//                      of this package: bitsim's robot with a 2D lidar, mounted higher
//   world_file         the world, default worlds/room.json of this package
//   real_time_factor   1 for real time, 2 for twice as fast, 0 for as fast as possible
//   step_size          Chrono's step [s]
//   x, y, yaw          where the robot starts [m, m, deg]; default the world file's start
//   control_period, cmd_vel_timeout, cmd_vel_stamped, publish_odom_tf, odom_frame, base_frame:
//                      see bitsim_ros2::BridgeConfig
//   publish_ground_truth   publish where the robot really is on ground_truth/odom, in the
//                      frame world, which only a simulation knows

#include "bitsim_ros2/conversions.h"
#include "bitsim_ros2/diff_drive_bridge.h"
#include "bitsim_ros2/world.h"

#include "bitsim/bitsim_consts.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/clock/clock.h"
#include "bitsim/runtime/runner.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono/physics/ChSystemNSC.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>

namespace
{

using bitsim::real_t;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;

const real_t PI = bitsim::consts::maths::PI;

int run(const rclcpp::Node::SharedPtr &node)
{
    const auto share = ament_index_cpp::get_package_share_directory("bitsim_ros2");
    auto robot_file = node->declare_parameter<std::string>("robot_file", "");
    if (robot_file.empty())
    {
        robot_file = share + "/robots/bitsim_diff_drive_robot_lidar.json";
    }
    const auto world_file =
        node->declare_parameter<std::string>("world_file", share + "/worlds/room.json");
    const real_t real_time_factor = node->declare_parameter<double>("real_time_factor", 1.0);
    const real_t step_size = node->declare_parameter<double>("step_size", 0.005);
    const real_t nan = std::numeric_limits<real_t>::quiet_NaN();
    const real_t x = node->declare_parameter<double>("x", nan);
    const real_t y = node->declare_parameter<double>("y", nan);
    const real_t yaw = node->declare_parameter<double>("yaw", nan);
    const bool publish_ground_truth = node->declare_parameter<bool>("publish_ground_truth", true);

    bitsim_ros2::BridgeConfig config;
    config.control_period =
        node->declare_parameter<double>("control_period", config.control_period);
    config.cmd_vel_timeout =
        node->declare_parameter<double>("cmd_vel_timeout", config.cmd_vel_timeout);
    config.cmd_vel_stamped =
        node->declare_parameter<bool>("cmd_vel_stamped", config.cmd_vel_stamped);
    config.publish_odom_tf =
        node->declare_parameter<bool>("publish_odom_tf", config.publish_odom_tf);
    config.odom_frame = node->declare_parameter<std::string>("odom_frame", config.odom_frame);
    config.base_frame = node->declare_parameter<std::string>("base_frame", config.base_frame);

    // The world and the robot
    const auto world = bitsim_ros2::World::load(world_file);
    chrono::ChSystemNSC system;
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    system.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
    system.GetSolver()->AsIterative()->SetMaxIterations(40);
    world.add_to(system);

    std::ifstream file(robot_file);
    if (!file)
    {
        RCLCPP_FATAL(node->get_logger(), "Cannot open the robot file %s", robot_file.c_str());
        return 1;
    }
    const auto robot_json = nlohmann::json::parse(file);
    CHRONO_DiffDriveRobot robot;
    robot.load(robot_json);
    const real_t x0 = std::isnan(x) ? world.start().x : x;
    const real_t y0 = std::isnan(y) ? world.start().y : y;
    const real_t yaw0 = std::isnan(yaw) ? world.start().yaw : yaw * PI / 180.0;
    robot.set_world_pose(x0, y0, yaw0);
    robot.add_to_sys(system);

    const auto floor = world.floor();
    robot.set_floor([floor](real_t fx, real_t fy) { return floor->reflectance(fx, fy); });
    if (auto camera = robot.get_camera())
    {
        camera->set_floor(floor);
    }

    // Waiting for the next tick steps the motors and Chrono
    bitsim::runtime::SimulationClock clock(
        step_size,
        [&](real_t dt)
        {
            robot.update(dt);
            system.DoStepDynamics(dt);
        },
        real_time_factor);

    bitsim_ros2::DiffDriveBridge bridge(node, bitsim_ros2::read_sensor_info(robot_json), config);
    bitsim::runtime::DiffDriveRunner runner(clock, robot);
    runner.add_observer(bridge.observer());

    if (publish_ground_truth)
    {
        auto truth_pub = node->create_publisher<nav_msgs::msg::Odometry>("ground_truth/odom", 10);
        auto next = std::make_shared<real_t>(0.0);
        runner.add_observer(
            [&robot, truth_pub, next,
             period = config.control_period](real_t t, bitsim::runtime::DiffDriveInterfaceBase &)
            {
                if (!rclcpp::ok())
                {
                    return false;
                }
                if (t + 1e-9 < *next)
                {
                    return true;
                }
                *next += period;
                const auto centre = robot.axle_center();
                const bitsim::runtime::DiffDriveInterfaceBase::Pose pose{centre.x(), centre.y(),
                                                                         robot.heading()};
                truth_pub->publish(bitsim_ros2::to_odometry(bitsim_ros2::to_time(t), "world",
                                                            "ground_truth", pose, 0.0, 0.0));
                return true;
            });
    }

    RCLCPP_INFO(node->get_logger(),
                "Simulating %s in %s, starting at (%.2f, %.2f), %.0f deg, real-time factor %.1f",
                robot_file.c_str(), world_file.c_str(), x0, y0, yaw0 * 180.0 / PI,
                real_time_factor);
    const auto stats = runner.run(bridge);
    RCLCPP_INFO(node->get_logger(), "Stopped after %.2f s of simulation, %zu commands received",
                stats.end_time, bridge.n_commands());
    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("bitsim_diff_drive_sim");
    int code = 1;
    try
    {
        code = run(node);
    }
    catch (const std::exception &e)
    {
        RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    }
    rclcpp::shutdown();
    return code;
}
