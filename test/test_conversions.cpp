#include "bitsim_ros2/conversions.h"

#include "bitsim/bitsim_consts.h"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>

namespace
{

using bitsim_ros2::SensorInfo;

const double PI = 3.14159265358979323846;

TEST(TestConversions, Time)
{
    const auto t = bitsim_ros2::to_time(12.345678901);
    EXPECT_EQ(t.sec, 12);
    EXPECT_EQ(t.nanosec, 345678901u);
    const auto zero = bitsim_ros2::to_time(0.0);
    EXPECT_EQ(zero.sec, 0);
    EXPECT_EQ(zero.nanosec, 0u);
}

TEST(TestConversions, YawToQuaternion)
{
    const auto q = bitsim_ros2::yaw_to_quaternion(PI / 2.0);
    EXPECT_NEAR(q.z, std::sqrt(0.5), 1e-12);
    EXPECT_NEAR(q.w, std::sqrt(0.5), 1e-12);
    EXPECT_DOUBLE_EQ(q.x, 0.0);
}

TEST(TestConversions, SnakeCase)
{
    EXPECT_EQ(bitsim_ros2::to_snake_case("FrontSonar"), "front_sonar");
    EXPECT_EQ(bitsim_ros2::to_snake_case("IMU"), "imu");
    EXPECT_EQ(bitsim_ros2::to_snake_case("IMUSensor"), "imu_sensor");
    EXPECT_EQ(bitsim_ros2::to_snake_case("LineSensor2"), "line_sensor2");
    EXPECT_EQ(bitsim_ros2::to_snake_case("left-wheel camera"), "left_wheel_camera");
}

TEST(TestConversions, SensorInfoOfTheLidarRobot)
{
    std::ifstream file(std::string(BITSIM_ROS2_SOURCE_DIR) +
                       "/robots/bitsim_diff_drive_robot_lidar.json");
    ASSERT_TRUE(file.good());
    const auto sensors = bitsim_ros2::read_sensor_info(nlohmann::json::parse(file));

    // 0.1 m ahead of the centre of the chassis and 0.12 m above it; the axle is 0.1 m behind
    // the centre, which is 0.16 m up
    const auto &lidar = sensors.at("Lidar");
    EXPECT_EQ(lidar.type, "lidar");
    EXPECT_EQ(lidar.topic, "lidar");
    EXPECT_EQ(lidar.frame_id, "lidar_link");
    EXPECT_NEAR(lidar.position[0], 0.2, 1e-12);
    EXPECT_NEAR(lidar.position[1], 0.0, 1e-12);
    EXPECT_NEAR(lidar.position[2], 0.28, 1e-12);
    EXPECT_NEAR(lidar.yaw, 0.0, 1e-12);
    EXPECT_NEAR(lidar.min_range, 0.15, 1e-12);
    EXPECT_NEAR(lidar.max_range, 12.0, 1e-12);
    EXPECT_NEAR(lidar.field_of_view, 2.0 * PI, 1e-12);
}

TEST(TestConversions, LaserScan)
{
    SensorInfo info;
    info.frame_id = "lidar_link";
    info.min_range = 0.15;
    info.max_range = 12.0;

    // bitsim's readings: a hit, nothing struck (max_range), no valid return (0), a hit
    const auto scan = bitsim_ros2::to_laser_scan(bitsim_ros2::to_time(1.5), info,
                                                 {1.25, 12.0, 0.0, 2.5}, -PI, PI / 2.0, 0.1);
    EXPECT_EQ(scan.header.frame_id, "lidar_link");
    EXPECT_EQ(scan.header.stamp.sec, 1);
    EXPECT_FLOAT_EQ(scan.angle_min, static_cast<float>(-PI));
    EXPECT_FLOAT_EQ(scan.angle_increment, static_cast<float>(PI / 2.0));
    EXPECT_FLOAT_EQ(scan.angle_max, static_cast<float>(PI / 2.0));
    EXPECT_FLOAT_EQ(scan.scan_time, 0.1f);
    EXPECT_FLOAT_EQ(scan.time_increment, 0.0f);
    EXPECT_FLOAT_EQ(scan.range_min, 0.15f);
    EXPECT_FLOAT_EQ(scan.range_max, 12.0f);
    ASSERT_EQ(scan.ranges.size(), 4u);
    EXPECT_FLOAT_EQ(scan.ranges[0], 1.25f);
    EXPECT_TRUE(std::isinf(scan.ranges[1]) && scan.ranges[1] > 0.0f);
    EXPECT_TRUE(std::isnan(scan.ranges[2]));
    EXPECT_FLOAT_EQ(scan.ranges[3], 2.5f);
    EXPECT_TRUE(scan.intensities.empty());

    // A reading below min_range is no valid return either
    const auto close =
        bitsim_ros2::to_laser_scan(bitsim_ros2::to_time(0.0), info, {0.1}, 0.0, 0.0, 0.0);
    EXPECT_TRUE(std::isnan(close.ranges.at(0)));
    EXPECT_FLOAT_EQ(close.angle_max, 0.0f);
}

TEST(TestConversions, SensorInfoOfTheBitsimRobot)
{
    std::ifstream file(bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json");
    ASSERT_TRUE(file.good());
    const auto sensors = bitsim_ros2::read_sensor_info(nlohmann::json::parse(file));

    // The wheels are 0.1 m behind the centre of the chassis, whose centre is 0.16 m up
    const auto &front = sensors.at("FrontSonar");
    EXPECT_EQ(front.type, "ultrasonic-range");
    EXPECT_EQ(front.topic, "front_sonar");
    EXPECT_EQ(front.frame_id, "front_sonar_link");
    EXPECT_NEAR(front.position[0], 0.37, 1e-12);
    EXPECT_NEAR(front.position[1], 0.0, 1e-12);
    EXPECT_NEAR(front.position[2], 0.21, 1e-12);
    EXPECT_NEAR(front.yaw, 0.0, 1e-12);
    EXPECT_NEAR(front.max_range, 4.0, 1e-12);
    EXPECT_NEAR(front.field_of_view, 15.0 * PI / 180.0, 1e-12);

    EXPECT_NEAR(sensors.at("RearSonar").yaw, PI, 1e-12);
    EXPECT_NEAR(sensors.at("RearSonar").position[0], -0.17, 1e-12);

    // The camera's frame is the middle of the floor it sees
    const auto &camera = sensors.at("FrontCamera");
    EXPECT_NEAR(camera.position[0], 0.35, 1e-12);
    EXPECT_NEAR(camera.position[2], 0.0, 1e-12);

    EXPECT_NEAR(sensors.at("IMU").gyro_noise, 0.002, 1e-12);
    EXPECT_EQ(sensors.at("LineSensor").topic, "line_sensor");
}

TEST(TestConversions, Range)
{
    SensorInfo info;
    info.frame_id = "front_sonar_link";
    info.min_range = 0.02;
    info.max_range = 4.0;
    const auto stamp = bitsim_ros2::to_time(1.5);

    const auto echo = bitsim_ros2::to_range(stamp, info, 1.25);
    EXPECT_FLOAT_EQ(echo.range, 1.25f);
    EXPECT_EQ(echo.header.frame_id, "front_sonar_link");
    EXPECT_EQ(echo.radiation_type, sensor_msgs::msg::Range::ULTRASOUND);

    EXPECT_TRUE(std::isinf(bitsim_ros2::to_range(stamp, info, -1.0).range));
    EXPECT_TRUE(std::isinf(bitsim_ros2::to_range(stamp, info, 5.0).range));
}

TEST(TestConversions, Imu)
{
    SensorInfo info;
    info.frame_id = "imu_link";
    info.gyro_noise = 0.01;
    info.accel_noise = 0.1;
    const auto imu =
        bitsim_ros2::to_imu(bitsim_ros2::to_time(0.0), info, {0.1, 0.2, 0.3}, {0.0, 0.0, 9.81});
    EXPECT_DOUBLE_EQ(imu.orientation_covariance[0], -1.0);
    EXPECT_DOUBLE_EQ(imu.angular_velocity.z, 0.3);
    EXPECT_DOUBLE_EQ(imu.linear_acceleration.z, 9.81);
    EXPECT_NEAR(imu.angular_velocity_covariance[4], 1e-4, 1e-15);
    EXPECT_NEAR(imu.linear_acceleration_covariance[8], 1e-2, 1e-15);
}

TEST(TestConversions, Image)
{
    cv::Mat grey(3, 4, CV_8UC1, cv::Scalar(7));
    grey.at<uchar>(2, 3) = 200;
    const auto mono = bitsim_ros2::to_image(bitsim_ros2::to_time(0.0), "camera", grey);
    EXPECT_EQ(mono.encoding, "mono8");
    EXPECT_EQ(mono.width, 4u);
    EXPECT_EQ(mono.height, 3u);
    EXPECT_EQ(mono.step, 4u);
    ASSERT_EQ(mono.data.size(), 12u);
    EXPECT_EQ(mono.data[11], 200);

    cv::Mat colour(2, 2, CV_8UC3, cv::Scalar(1, 2, 3));
    const auto bgr = bitsim_ros2::to_image(bitsim_ros2::to_time(0.0), "camera", colour);
    EXPECT_EQ(bgr.encoding, "bgr8");
    EXPECT_EQ(bgr.step, 6u);
    EXPECT_EQ(bgr.data[2], 3);

    EXPECT_THROW(
        bitsim_ros2::to_image(bitsim_ros2::to_time(0.0), "camera", cv::Mat(2, 2, CV_32FC1)),
        std::invalid_argument);
}

TEST(TestConversions, OdometryAndItsTransform)
{
    const bitsim::runtime::DiffDriveInterfaceBase::Pose pose{1.0, 2.0, PI / 2.0};
    const auto odometry =
        bitsim_ros2::to_odometry(bitsim_ros2::to_time(3.0), "odom", "base_link", pose, 0.5, 0.1);
    EXPECT_EQ(odometry.header.frame_id, "odom");
    EXPECT_EQ(odometry.child_frame_id, "base_link");
    EXPECT_DOUBLE_EQ(odometry.pose.pose.position.y, 2.0);
    EXPECT_DOUBLE_EQ(odometry.twist.twist.linear.x, 0.5);
    EXPECT_DOUBLE_EQ(odometry.twist.twist.angular.z, 0.1);

    const auto transform = bitsim_ros2::to_transform(odometry);
    EXPECT_EQ(transform.header.frame_id, "odom");
    EXPECT_EQ(transform.child_frame_id, "base_link");
    EXPECT_DOUBLE_EQ(transform.transform.translation.x, 1.0);
    EXPECT_NEAR(transform.transform.rotation.z, std::sqrt(0.5), 1e-12);
}

} // namespace
