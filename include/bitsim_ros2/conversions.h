#ifndef BITSIM_ROS2_CONVERSIONS_H
#define BITSIM_ROS2_CONVERSIONS_H

// From bitsim's types to ROS 2 messages. bitsim and ROS share their conventions (REP 103): SI
// units, x forward, y left, z up, angles counterclockwise.

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/diff_drive_interface_base.h"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <opencv2/core.hpp>

#include <array>
#include <map>
#include <string>
#include <vector>

namespace bitsim_ros2
{

using bitsim::real_t;

///
/// @brief A ROS time from bitsim's time [s]
///
builtin_interfaces::msg::Time to_time(real_t seconds);

///
/// @brief The quaternion of a rotation by yaw [rad] about z
///
geometry_msgs::msg::Quaternion yaw_to_quaternion(real_t yaw);

///
/// @brief A ROS name from a bitsim sensor name: FrontSonar is front_sonar, IMU is imu
///
std::string to_snake_case(const std::string &name);

///
/// @brief What the bridge needs to know of a sensor besides its readings, from its entry in the
/// robot file
///
struct SensorInfo
{
    std::string type;     // the "type" of the entry, e.g. ultrasonic-range
    std::string frame_id; // e.g. front_sonar_link
    std::string topic;    // e.g. front_sonar
    // Where it is on the robot, relative to base_link [m], and which way it faces [rad]
    std::array<real_t, 3> position{0.0, 0.0, 0.0};
    real_t yaw{0.0};
    // Range sensors and lidars
    real_t min_range{0.0};
    real_t max_range{0.0};
    real_t field_of_view{0.0}; // [rad]
    // The IMU
    real_t gyro_noise{0.0};
    real_t accel_noise{0.0};
};

///
/// @brief The sensors of a robot file by sensor name, with their positions relative to base_link,
/// the centre of the axle of the driven wheels on the ground (REP 105). The robot file gives the
/// positions relative to the centre of the chassis
///
std::map<std::string, SensorInfo> read_sensor_info(const nlohmann::json &robot);

///
/// @brief The pose of base_link from its odometry, and how fast it moves
///
/// @param stamp The time of the pose
/// @param pose Where base_link is in the odometry frame
/// @param v The speed along x of base_link [m/s]
/// @param omega The turning rate [rad/s]
///
nav_msgs::msg::Odometry to_odometry(const builtin_interfaces::msg::Time &stamp,
                                    const std::string &odom_frame, const std::string &base_frame,
                                    const bitsim::runtime::DiffDriveInterfaceBase::Pose &pose,
                                    real_t v, real_t omega);

///
/// @brief The transform of an odometry message: from its frame to its child frame
///
geometry_msgs::msg::TransformStamped to_transform(const nav_msgs::msg::Odometry &odometry);

///
/// @brief The transform from base_link to a sensor
///
geometry_msgs::msg::TransformStamped to_transform(const builtin_interfaces::msg::Time &stamp,
                                                  const std::string &base_frame,
                                                  const SensorInfo &sensor);

///
/// @brief A range message. A distance below 0 or beyond the maximum range is no echo, +inf
///
sensor_msgs::msg::Range to_range(const builtin_interfaces::msg::Time &stamp,
                                 const SensorInfo &sensor, real_t distance);

///
/// @brief A laser scan from the ranges of a lidar, as bitsim reads them (REP 117): a range of
/// max_range or more, where bitsim's beam struck nothing, is +inf; a range of 0 or below
/// min_range, where it had no valid return, is NaN
///
/// @param angle_min The angle of the first beam in the sensor's frame, counterclockwise from its
/// x axis [rad]
/// @param angle_increment The angle between two beams [rad]
/// @param scan_time The time between two scans [s]; 0 if unknown
///
sensor_msgs::msg::LaserScan to_laser_scan(const builtin_interfaces::msg::Time &stamp,
                                          const SensorInfo &sensor,
                                          const std::vector<real_t> &ranges, real_t angle_min,
                                          real_t angle_increment, real_t scan_time);

///
/// @brief An IMU message, with no orientation: bitsim's IMU measures rates and accelerations
///
sensor_msgs::msg::Imu to_imu(const builtin_interfaces::msg::Time &stamp, const SensorInfo &sensor,
                             const std::array<real_t, 3> &angular_velocity,
                             const std::array<real_t, 3> &acceleration);

///
/// @brief An image message: mono8 for a grey image, bgr8 for a colour one
/// @throws std::invalid_argument for an image that is neither 8 bit grey nor 8 bit BGR
///
sensor_msgs::msg::Image to_image(const builtin_interfaces::msg::Time &stamp,
                                 const std::string &frame_id, const cv::Mat &image);

///
/// @brief The readings of any sensor, for the sensors with no standard message
///
std_msgs::msg::Float32MultiArray to_array(const std::vector<real_t> &values);

} // namespace bitsim_ros2

#endif // BITSIM_ROS2_CONVERSIONS_H
