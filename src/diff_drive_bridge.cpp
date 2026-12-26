#include "bitsim_ros2/diff_drive_bridge.h"

#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/lidar_sensor.h"
#include "bitsim/sensors/ultrasonic_sensor.h"

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <cmath>
#include <stdexcept>

namespace bitsim_ros2
{

namespace
{

// Wrap an angle difference to [-pi, pi]
real_t wrap(real_t angle) { return std::remainder(angle, 2.0 * 3.14159265358979323846); }

} // namespace

DiffDriveBridge::DiffDriveBridge(rclcpp::Node::SharedPtr node,
                                 std::map<std::string, SensorInfo> sensors,
                                 const BridgeConfig &config)
    : node_(std::move(node)), sensors_(std::move(sensors)), config_(config)
{
    if (!node_)
    {
        throw std::invalid_argument("DiffDriveBridge needs a node");
    }
    if (!(config_.control_period > 0.0))
    {
        throw std::invalid_argument("DiffDriveBridge: the control period must be positive");
    }
}

void DiffDriveBridge::setup(bitsim::runtime::DiffDriveInterfaceBase &io)
{
    if (config_.cmd_vel_stamped)
    {
        twist_stamped_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
            "cmd_vel", 10,
            [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
            { on_command_(msg->twist.linear.x, msg->twist.angular.z); });
    }
    else
    {
        twist_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10,
            [this](geometry_msgs::msg::Twist::ConstSharedPtr msg)
            { on_command_(msg->linear.x, msg->angular.z); });
    }
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    if (config_.publish_clock)
    {
        clock_pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    }
    if (config_.publish_odom_tf)
    {
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
    }
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*node_);

    // A publisher for each sensor of the robot that the robot file describes
    std::vector<geometry_msgs::msg::TransformStamped> sensor_frames;
    for (const auto &sensor : io.sensors())
    {
        const auto info = sensors_.find(sensor->sensor_name());
        if (info == sensors_.end())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "The sensor %s is not in the robot file; it is not published",
                        sensor->sensor_name().c_str());
            continue;
        }
        const auto &topic = info->second.topic;
        const auto qos = rclcpp::SensorDataQoS();
        if (std::dynamic_pointer_cast<bitsim::sensors::UltrasonicSensor>(sensor))
        {
            sensor_pubs_[sensor->sensor_name()] =
                node_->create_publisher<sensor_msgs::msg::Range>(topic, qos);
        }
        else if (std::dynamic_pointer_cast<bitsim::sensors::IMUSensor>(sensor))
        {
            sensor_pubs_[sensor->sensor_name()] =
                node_->create_publisher<sensor_msgs::msg::Imu>(topic, qos);
        }
        else if (std::dynamic_pointer_cast<bitsim::sensors::LidarSensor>(sensor))
        {
            sensor_pubs_[sensor->sensor_name()] =
                node_->create_publisher<sensor_msgs::msg::LaserScan>(topic, qos);
        }
        else if (std::dynamic_pointer_cast<bitsim::sensors::DownwardCamera>(sensor))
        {
            sensor_pubs_[sensor->sensor_name()] =
                node_->create_publisher<sensor_msgs::msg::Image>(topic + "/image_raw", qos);
        }
        else
        {
            sensor_pubs_[sensor->sensor_name()] =
                node_->create_publisher<std_msgs::msg::Float32MultiArray>(topic, qos);
        }
        sensor_frames.push_back(to_transform(to_time(0.0), config_.base_frame, info->second));
    }
    if (!sensor_frames.empty())
    {
        static_tf_broadcaster_->sendTransform(sensor_frames);
    }
}

void DiffDriveBridge::on_command_(real_t v, real_t omega)
{
    command_ = {v, omega};
    command_pending_ = true;
    ++n_commands_;
}

void DiffDriveBridge::on_sensors(const std::vector<sensor_ptr> &read, real_t t)
{
    for (const auto &sensor : read)
    {
        publish_sensor_(*sensor, t);
    }
}

void DiffDriveBridge::publish_sensor_(const bitsim::sensors::SensorBase &sensor, real_t t)
{
    const auto pub = sensor_pubs_.find(sensor.sensor_name());
    if (pub == sensor_pubs_.end())
    {
        return;
    }
    const auto &info = sensors_.at(sensor.sensor_name());
    const auto stamp = to_time(t);

    if (const auto *range = dynamic_cast<const bitsim::sensors::UltrasonicSensor *>(&sensor))
    {
        std::static_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::Range>>(pub->second)
            ->publish(to_range(stamp, info, range->distance()));
    }
    else if (const auto *imu = dynamic_cast<const bitsim::sensors::IMUSensor *>(&sensor))
    {
        std::static_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::Imu>>(pub->second)
            ->publish(to_imu(stamp, info, imu->angular_velocity(), imu->acceleration()));
    }
    else if (const auto *lidar = dynamic_cast<const bitsim::sensors::LidarSensor *>(&sensor))
    {
        // bitsim measures the beams from the chassis' x axis; the scan's frame is the lidar's,
        // which the static transform turns by the lidar's yaw
        const auto &backend = *lidar->lidar_backend();
        const real_t rate = lidar->update_rate();
        std::static_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::LaserScan>>(pub->second)
            ->publish(to_laser_scan(stamp, info, lidar->last_read_values(),
                                    backend.angle_min() - backend.yaw(), backend.angle_increment(),
                                    rate > 0.0 ? 1.0 / rate : 0.0));
    }
    else if (const auto *camera = dynamic_cast<const bitsim::sensors::DownwardCamera *>(&sensor))
    {
        if (!camera->last_image().empty())
        {
            std::static_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::Image>>(pub->second)
                ->publish(to_image(stamp, info.frame_id, camera->last_image()));
        }
    }
    else
    {
        std::static_pointer_cast<rclcpp::Publisher<std_msgs::msg::Float32MultiArray>>(pub->second)
            ->publish(to_array(sensor.last_read_values()));
    }
}

void DiffDriveBridge::step(real_t t, bitsim::runtime::DiffDriveInterfaceBase &io)
{
    // The latest command, until it is too old
    if (command_pending_)
    {
        command_time_ = t;
        command_pending_ = false;
    }
    const bool fresh = command_time_ && t - *command_time_ <= config_.cmd_vel_timeout;
    if (fresh)
    {
        io.set_velocity(command_.v, command_.omega);
    }
    else
    {
        io.stop();
    }

    // The odometry, and the speed from how it changed since the last step
    const auto pose = io.odometry();
    real_t v = 0.0;
    real_t omega = 0.0;
    if (last_pose_ && t > last_pose_time_)
    {
        const real_t dt = t - last_pose_time_;
        const real_t dx = pose.x - last_pose_->x;
        const real_t dy = pose.y - last_pose_->y;
        // The distance along the heading, positive forwards
        const real_t heading = last_pose_->yaw + 0.5 * wrap(pose.yaw - last_pose_->yaw);
        v = (dx * std::cos(heading) + dy * std::sin(heading)) / dt;
        omega = wrap(pose.yaw - last_pose_->yaw) / dt;
    }
    last_pose_ = pose;
    last_pose_time_ = t;

    const auto odometry =
        to_odometry(to_time(t), config_.odom_frame, config_.base_frame, pose, v, omega);
    odom_pub_->publish(odometry);
    if (tf_broadcaster_)
    {
        tf_broadcaster_->sendTransform(to_transform(odometry));
    }
}

bitsim::runtime::DiffDriveRunner::Observer DiffDriveBridge::observer()
{
    return [this](real_t t, bitsim::runtime::DiffDriveInterfaceBase &)
    {
        // A signal shuts ROS down between two ticks
        if (!rclcpp::ok())
        {
            return false;
        }
        if (clock_pub_)
        {
            rosgraph_msgs::msg::Clock clock;
            clock.clock = to_time(t);
            clock_pub_->publish(clock);
        }
        rclcpp::spin_some(node_);
        return rclcpp::ok();
    };
}

} // namespace bitsim_ros2
