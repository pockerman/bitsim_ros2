#ifndef BITSIM_ROS2_DIFF_DRIVE_BRIDGE_H
#define BITSIM_ROS2_DIFF_DRIVE_BRIDGE_H

#include "bitsim_ros2/conversions.h"

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/runner.h"

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace bitsim_ros2
{

///
/// @brief How the bridge talks to ROS
///
struct BridgeConfig
{
    std::string odom_frame{"odom"};
    std::string base_frame{"base_link"};
    ///
    /// @brief Whether to broadcast odom -> base_link; off when another node, such as an EKF of
    /// robot_localization, publishes it
    ///
    bool publish_odom_tf{true};
    ///
    /// @brief Whether cmd_vel is a TwistStamped, as recent Nav2 and ros2_control publish, rather
    /// than a Twist
    ///
    bool cmd_vel_stamped{false};
    ///
    /// @brief Stop the robot when no command has come for this long, in simulated time [s]
    ///
    real_t cmd_vel_timeout{0.5};
    ///
    /// @brief How often the bridge applies the latest command and publishes the odometry [s]
    ///
    real_t control_period{0.02};
    ///
    /// @brief Whether to publish /clock, so that ROS nodes with use_sim_time follow the simulation
    ///
    bool publish_clock{true};
};

///
/// @brief Connects a bitsim differential drive robot to ROS 2
///
/// @details The bridge is a bitsim::runtime::DiffDriveApp, run by a bitsim::runtime::Runner like
/// any robot application:
/// - every control period it drives the robot at the latest velocity on cmd_vel, or stops it when
///   commands stop coming, and publishes its odometry on odom and as the transform
///   odom -> base_link;
/// - whenever the runner reads a sensor it publishes it on the sensor's topic, at the sensor's own
///   rate: a sensor_msgs/Range for an ultrasonic-range, a sensor_msgs/Imu for an imu, a
///   sensor_msgs/LaserScan for a lidar, a sensor_msgs/Image on <name>/image_raw for a
///   downward-camera, and a std_msgs/Float32MultiArray for the others. The transforms from
///   base_link to the sensors are published once, as static transforms.
///
/// Its observer(), which the runner calls at every tick, publishes /clock and lets the node handle
/// its callbacks; it stops the run when ROS shuts down. All messages carry the simulation's time.
///
class DiffDriveBridge : public bitsim::runtime::DiffDriveApp
{
  public:
    ///
    /// @param node The node to publish and subscribe with
    /// @param sensors The robot's sensors by name, read_sensor_info()
    ///
    DiffDriveBridge(rclcpp::Node::SharedPtr node, std::map<std::string, SensorInfo> sensors,
                    const BridgeConfig &config = BridgeConfig());

    real_t control_period() const override { return config_.control_period; }

    void setup(bitsim::runtime::DiffDriveInterfaceBase &io) override;
    void on_sensors(const std::vector<sensor_ptr> &read, real_t t) override;
    void step(real_t t, bitsim::runtime::DiffDriveInterfaceBase &io) override;

    ///
    /// @brief What the runner calls at every tick: publish /clock, handle the node's callbacks,
    /// and stop when ROS shuts down
    ///
    bitsim::runtime::DiffDriveRunner::Observer observer();

    const BridgeConfig &config() const noexcept { return config_; }

    ///
    /// @brief How many commands have come on cmd_vel
    ///
    std::size_t n_commands() const noexcept { return n_commands_; }

  private:
    struct Command
    {
        real_t v{0.0};
        real_t omega{0.0};
    };

    void on_command_(real_t v, real_t omega);
    void publish_sensor_(const bitsim::sensors::SensorBase &sensor, real_t t);

    rclcpp::Node::SharedPtr node_;
    std::map<std::string, SensorInfo> sensors_;
    BridgeConfig config_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_stamped_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    std::map<std::string, rclcpp::PublisherBase::SharedPtr> sensor_pubs_;

    // The latest command, and the simulated time it arrived; it arrives between ticks, and is
    // stamped with the time of the tick that handles it
    Command command_;
    std::optional<real_t> command_time_;
    bool command_pending_{false};
    std::size_t n_commands_{0};

    // The previous odometry, to estimate the speed
    std::optional<bitsim::runtime::DiffDriveInterfaceBase::Pose> last_pose_;
    real_t last_pose_time_{0.0};
};

} // namespace bitsim_ros2

#endif // BITSIM_ROS2_DIFF_DRIVE_BRIDGE_H
