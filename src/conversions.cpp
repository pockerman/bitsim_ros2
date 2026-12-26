#include "bitsim_ros2/conversions.h"

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace bitsim_ros2
{

namespace
{

const real_t PI = 3.14159265358979323846;

std::array<real_t, 3> read_xyz(const nlohmann::json &j, const std::string &key)
{
    if (!j.contains(key))
    {
        return {0.0, 0.0, 0.0};
    }
    const auto v = j.at(key).get<std::vector<real_t>>();
    if (v.size() != 3)
    {
        throw std::invalid_argument("read_sensor_info: " + key + " needs 3 values");
    }
    return {v[0], v[1], v[2]};
}

} // namespace

builtin_interfaces::msg::Time to_time(real_t seconds)
{
    const auto nanoseconds = static_cast<std::int64_t>(std::llround(seconds * 1.0e9));
    builtin_interfaces::msg::Time time;
    time.sec = static_cast<std::int32_t>(nanoseconds / 1000000000);
    time.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000);
    return time;
}

geometry_msgs::msg::Quaternion yaw_to_quaternion(real_t yaw)
{
    geometry_msgs::msg::Quaternion q;
    q.x = 0.0;
    q.y = 0.0;
    q.z = std::sin(0.5 * yaw);
    q.w = std::cos(0.5 * yaw);
    return q;
}

std::string to_snake_case(const std::string &name)
{
    std::string snake;
    for (std::size_t i = 0; i < name.size(); ++i)
    {
        const auto c = static_cast<unsigned char>(name[i]);
        if (std::isupper(c))
        {
            // A new word starts at an upper case letter after a lower case one or a digit, or
            // before a lower case one in a run of capitals: IMUSensor is imu_sensor
            const bool after_lower =
                i > 0 && (std::islower(static_cast<unsigned char>(name[i - 1])) ||
                          std::isdigit(static_cast<unsigned char>(name[i - 1])));
            const bool ends_capitals = i > 0 && i + 1 < name.size() &&
                                       std::isupper(static_cast<unsigned char>(name[i - 1])) &&
                                       std::islower(static_cast<unsigned char>(name[i + 1]));
            if ((after_lower || ends_capitals) && !snake.empty() && snake.back() != '_')
            {
                snake += '_';
            }
            snake += static_cast<char>(std::tolower(c));
        }
        else if (std::isalnum(c))
        {
            snake += static_cast<char>(c);
        }
        else if (!snake.empty() && snake.back() != '_')
        {
            snake += '_';
        }
    }
    while (!snake.empty() && snake.back() == '_')
    {
        snake.pop_back();
    }
    return snake;
}

std::map<std::string, SensorInfo> read_sensor_info(const nlohmann::json &robot)
{
    // base_link is the centre of the axle, on the ground. In the robot file the wheels are where
    // they are when the robot is loaded, standing on the ground, and the sensors are relative to
    // the centre of the chassis, which sits just above the axle (CHRONO_DiffDriveRobot)
    const auto &left = robot.at("left-wheel");
    const auto &right = robot.at("right-wheel");
    const auto &chassis = robot.at("chassis");
    const real_t wheel_radius = robot.at("robot-data").at("wheel_radius").get<real_t>();
    const real_t axle_x = 0.5 * (left.at("pos_x").get<real_t>() + right.at("pos_x").get<real_t>());
    const real_t axle_y = 0.5 * (left.at("pos_y").get<real_t>() + right.at("pos_y").get<real_t>());
    const std::array<real_t, 3> chassis_centre{
        chassis.value("pos_x", 0.0) - axle_x, chassis.value("pos_y", 0.0) - axle_y,
        wheel_radius + 0.5 * chassis.at("chassis_z").get<real_t>() + 0.01};

    std::map<std::string, SensorInfo> sensors;
    for (const auto &[key, entry] : robot.at("sensors").at("sensors").items())
    {
        if (!entry.is_object() || !entry.value("enable", true))
        {
            continue;
        }
        SensorInfo info;
        const auto name = entry.value("name", key);
        info.type = entry.value("type", std::string());
        info.topic = to_snake_case(name);
        info.frame_id = info.topic + "_link";

        auto position = read_xyz(entry, "frame_pos");
        if (info.type == "downward-camera")
        {
            // The middle of the floor it sees: offset ahead of the axle, on the ground
            position = {entry.value("offset", 0.0) - chassis_centre[0], -chassis_centre[1],
                        -chassis_centre[2]};
        }
        else if (info.type == "infrared-array" && entry.contains("elements"))
        {
            // The middle of the elements
            const auto elements = entry.at("elements").get<std::vector<std::vector<real_t>>>();
            std::array<real_t, 3> sum{0.0, 0.0, 0.0};
            for (const auto &e : elements)
            {
                for (std::size_t k = 0; k < 3 && k < e.size(); ++k)
                {
                    sum[k] += e[k];
                }
            }
            for (auto &s : sum)
            {
                s /= elements.empty() ? 1.0 : static_cast<real_t>(elements.size());
            }
            position = sum;
        }
        info.position = {chassis_centre[0] + position[0], chassis_centre[1] + position[1],
                         chassis_centre[2] + position[2]};
        info.yaw = entry.value("yaw", 0.0) * PI / 180.0;

        if (info.type == "lidar")
        {
            info.min_range = entry.value("min_range", 0.0);
            info.max_range = entry.value("max_range", 0.0);
            info.field_of_view = entry.value("field_of_view", 0.0) * PI / 180.0;
        }
        else
        {
            info.min_range = entry.value("min_distance", 0.0);
            info.max_range = entry.value("max_distance", 0.0);
            info.field_of_view = entry.value("beam_angle", 0.0) * PI / 180.0;
        }
        info.gyro_noise = entry.value("gyro_noise", 0.0);
        info.accel_noise = entry.value("accel_noise", 0.0);
        sensors[name] = info;
    }
    return sensors;
}

nav_msgs::msg::Odometry to_odometry(const builtin_interfaces::msg::Time &stamp,
                                    const std::string &odom_frame, const std::string &base_frame,
                                    const bitsim::runtime::DiffDriveInterfaceBase::Pose &pose,
                                    real_t v, real_t omega)
{
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = odom_frame;
    odometry.child_frame_id = base_frame;
    odometry.pose.pose.position.x = pose.x;
    odometry.pose.pose.position.y = pose.y;
    odometry.pose.pose.orientation = yaw_to_quaternion(pose.yaw);
    odometry.twist.twist.linear.x = v;
    odometry.twist.twist.angular.z = omega;

    // Odometry drifts: a small uncertainty on the plane, and none known about z, roll and pitch,
    // which a ground robot keeps at 0
    for (const std::size_t i : {0, 7, 35})
    {
        odometry.pose.covariance[i] = 1.0e-3;
        odometry.twist.covariance[i] = 1.0e-3;
    }
    for (const std::size_t i : {14, 21, 28})
    {
        odometry.pose.covariance[i] = 1.0e6;
        odometry.twist.covariance[i] = 1.0e6;
    }
    return odometry;
}

geometry_msgs::msg::TransformStamped to_transform(const nav_msgs::msg::Odometry &odometry)
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = odometry.child_frame_id;
    transform.transform.translation.x = odometry.pose.pose.position.x;
    transform.transform.translation.y = odometry.pose.pose.position.y;
    transform.transform.translation.z = odometry.pose.pose.position.z;
    transform.transform.rotation = odometry.pose.pose.orientation;
    return transform;
}

geometry_msgs::msg::TransformStamped to_transform(const builtin_interfaces::msg::Time &stamp,
                                                  const std::string &base_frame,
                                                  const SensorInfo &sensor)
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = base_frame;
    transform.child_frame_id = sensor.frame_id;
    transform.transform.translation.x = sensor.position[0];
    transform.transform.translation.y = sensor.position[1];
    transform.transform.translation.z = sensor.position[2];
    transform.transform.rotation = yaw_to_quaternion(sensor.yaw);
    return transform;
}

sensor_msgs::msg::Range to_range(const builtin_interfaces::msg::Time &stamp,
                                 const SensorInfo &sensor, real_t distance)
{
    sensor_msgs::msg::Range range;
    range.header.stamp = stamp;
    range.header.frame_id = sensor.frame_id;
    range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    range.field_of_view = static_cast<float>(sensor.field_of_view);
    range.min_range = static_cast<float>(sensor.min_range);
    range.max_range = static_cast<float>(sensor.max_range);
    const bool echo = distance >= 0.0 && (sensor.max_range <= 0.0 || distance <= sensor.max_range);
    range.range = echo ? static_cast<float>(distance) : std::numeric_limits<float>::infinity();
    return range;
}

sensor_msgs::msg::LaserScan to_laser_scan(const builtin_interfaces::msg::Time &stamp,
                                          const SensorInfo &sensor,
                                          const std::vector<real_t> &ranges, real_t angle_min,
                                          real_t angle_increment, real_t scan_time)
{
    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = stamp;
    scan.header.frame_id = sensor.frame_id;
    scan.angle_min = static_cast<float>(angle_min);
    scan.angle_increment = static_cast<float>(angle_increment);
    scan.angle_max = static_cast<float>(
        angle_min +
        angle_increment * (ranges.empty() ? 0.0 : static_cast<real_t>(ranges.size() - 1)));
    // bitsim casts all the beams of a scan at once
    scan.time_increment = 0.0f;
    scan.scan_time = static_cast<float>(scan_time);
    scan.range_min = static_cast<float>(sensor.min_range);
    scan.range_max = static_cast<float>(sensor.max_range);
    scan.ranges.reserve(ranges.size());
    for (const real_t r : ranges)
    {
        if (sensor.max_range > 0.0 && r >= sensor.max_range)
        {
            scan.ranges.push_back(std::numeric_limits<float>::infinity());
        }
        else if (r <= 0.0 || r < sensor.min_range)
        {
            scan.ranges.push_back(std::numeric_limits<float>::quiet_NaN());
        }
        else
        {
            scan.ranges.push_back(static_cast<float>(r));
        }
    }
    return scan;
}

sensor_msgs::msg::Imu to_imu(const builtin_interfaces::msg::Time &stamp, const SensorInfo &sensor,
                             const std::array<real_t, 3> &angular_velocity,
                             const std::array<real_t, 3> &acceleration)
{
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = sensor.frame_id;
    imu.orientation_covariance[0] = -1.0; // no orientation
    imu.angular_velocity.x = angular_velocity[0];
    imu.angular_velocity.y = angular_velocity[1];
    imu.angular_velocity.z = angular_velocity[2];
    imu.linear_acceleration.x = acceleration[0];
    imu.linear_acceleration.y = acceleration[1];
    imu.linear_acceleration.z = acceleration[2];
    for (const std::size_t i : {0, 4, 8})
    {
        imu.angular_velocity_covariance[i] = sensor.gyro_noise * sensor.gyro_noise;
        imu.linear_acceleration_covariance[i] = sensor.accel_noise * sensor.accel_noise;
    }
    return imu;
}

sensor_msgs::msg::Image to_image(const builtin_interfaces::msg::Time &stamp,
                                 const std::string &frame_id, const cv::Mat &image)
{
    std::string encoding;
    if (image.type() == CV_8UC1)
    {
        encoding = "mono8";
    }
    else if (image.type() == CV_8UC3)
    {
        encoding = "bgr8";
    }
    else
    {
        throw std::invalid_argument("to_image: the image must be 8 bit grey or 8 bit BGR");
    }

    sensor_msgs::msg::Image message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id;
    message.height = static_cast<std::uint32_t>(image.rows);
    message.width = static_cast<std::uint32_t>(image.cols);
    message.encoding = encoding;
    message.is_bigendian = 0;
    message.step = static_cast<std::uint32_t>(image.cols * image.elemSize());
    message.data.resize(static_cast<std::size_t>(message.step) * image.rows);
    for (int r = 0; r < image.rows; ++r)
    {
        std::memcpy(message.data.data() + static_cast<std::size_t>(r) * message.step, image.ptr(r),
                    message.step);
    }
    return message;
}

std_msgs::msg::Float32MultiArray to_array(const std::vector<real_t> &values)
{
    std_msgs::msg::Float32MultiArray array;
    array.data.assign(values.begin(), values.end());
    return array;
}

} // namespace bitsim_ros2
