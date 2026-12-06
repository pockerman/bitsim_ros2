#include "bitsim_ros2/diff_drive_bridge.h"

#include "bitsim/runtime/clock.h"
#include "bitsim/runtime/runner.h"
#include "bitsim/sensors/backends/lidar_backend_base.h"
#include "bitsim/sensors/lidar_sensor.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <gtest/gtest.h>

#include <any>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using bitsim::real_t;

// A sensor of a type with no standard message, read at 10 Hz
class Thermometer : public bitsim::sensors::SensorBase
{
  public:
    Thermometer() : SensorBase("Thermometer", "Thermometer") { set_update_rate(10.0); }
    void init() override
    {
        values_.assign(1, 21.5);
        enable();
    }
    const std::vector<real_t> &read_values() override { return values_; }
    std::string backend_type_str() const override { return "TEST"; }
    std::string sensor_units() const override { return "C"; }
};

// A lidar of 4 beams round a full circle, turned to face left, that always reads a hit, nothing
// (max_range), no valid return (0) and a hit
class FakeLidarBackend : public bitsim::sensors::backends::LidarBackendBase
{
  public:
    FakeLidarBackend() : LidarBackendBase("TEST")
    {
        set_scan(4, 2.0 * 3.14159265358979323846);
        set_yaw(0.5 * 3.14159265358979323846);
        set_range_limits(0.15, 12.0);
    }
    std::vector<real_t> read_values() override { return {1.25, 12.0, 0.0, 2.5}; }
    void load_from_json(const std::string &) override {}
#ifdef BITSIM_CHRONO
    void add_visual_shape(const std::unordered_map<std::string, std::any> &) override {}
#endif
};

// A robot that moves along x at the commanded speed
class FakeRobot : public bitsim::runtime::DiffDriveIO
{
  public:
    bitsim::sensors::SensorManager &sensors() override { return sensors_; }
    void set_velocity(real_t v, real_t omega) override
    {
        v_ = v;
        omega_ = omega;
    }
    void sync(real_t t) override
    {
        pose_.x += v_ * (t - last_);
        pose_.yaw += omega_ * (t - last_);
        last_ = t;
    }
    Pose odometry() const override { return pose_; }

    bitsim::sensors::SensorManager sensors_;
    real_t v_{0.0};
    real_t omega_{0.0};

  private:
    real_t last_{0.0};
    Pose pose_;
};

class TestBridge : public ::testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        // Keep the test's traffic on this computer
        setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 0);
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(TestBridge, CommandsTheRobotAndPublishesItsState)
{
    FakeRobot robot;
    auto thermometer = std::make_shared<Thermometer>();
    thermometer->init();
    robot.sensors_.add(thermometer);

    bitsim_ros2::SensorInfo info;
    info.type = "thermometer";
    info.topic = "thermometer";
    info.frame_id = "thermometer_link";
    info.position = {0.1, 0.0, 0.2};

    auto bridge_node = std::make_shared<rclcpp::Node>("bitsim_bridge_under_test");
    bitsim_ros2::BridgeConfig config;
    config.control_period = 0.02;
    config.cmd_vel_timeout = 0.3;
    bitsim_ros2::DiffDriveBridge bridge(bridge_node, {{"Thermometer", info}}, config);

    // The other side: a node that commands the robot and listens to what the bridge publishes
    auto test_node = std::make_shared<rclcpp::Node>("bitsim_bridge_tester");
    auto cmd_pub = test_node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    std::vector<nav_msgs::msg::Odometry> odometry;
    std::vector<rosgraph_msgs::msg::Clock> clock_messages;
    std::vector<std_msgs::msg::Float32MultiArray> temperatures;
    std::size_t n_tf = 0;
    std::size_t n_static_tf = 0;
    auto odom_sub = test_node->create_subscription<nav_msgs::msg::Odometry>(
        "odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr m) { odometry.push_back(*m); });
    auto clock_sub = test_node->create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", 10,
        [&](rosgraph_msgs::msg::Clock::ConstSharedPtr m) { clock_messages.push_back(*m); });
    auto temperature_sub = test_node->create_subscription<std_msgs::msg::Float32MultiArray>(
        "thermometer", rclcpp::SensorDataQoS(),
        [&](std_msgs::msg::Float32MultiArray::ConstSharedPtr m) { temperatures.push_back(*m); });
    auto tf_sub = test_node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", 10, [&](tf2_msgs::msg::TFMessage::ConstSharedPtr) { ++n_tf; });
    auto static_tf_sub = test_node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(10).transient_local(),
        [&](tf2_msgs::msg::TFMessage::ConstSharedPtr m)
        {
            for (const auto &t : m->transforms)
            {
                n_static_tf += t.child_frame_id == "thermometer_link" ? 1 : 0;
            }
        });

    // Real time, so that the nodes discover each other while it runs
    bitsim::runtime::SimulationClock clock(
        0.01, [](real_t) {}, 1.0);
    bitsim::runtime::DiffDriveRunner runner(clock, robot);
    runner.add_observer(bridge.observer());

    // Command 0.3 m/s and 0.1 rad/s for the first 1.5 s, then nothing
    real_t v_at_1_5 = -1.0;
    runner.add_observer(
        [&](real_t t, bitsim::runtime::DiffDriveIO &)
        {
            if (t < 1.5)
            {
                geometry_msgs::msg::Twist cmd;
                cmd.linear.x = 0.3;
                cmd.angular.z = 0.1;
                cmd_pub->publish(cmd);
            }
            if (std::abs(t - 1.5) < 1e-6)
            {
                v_at_1_5 = robot.v_;
            }
            rclcpp::spin_some(test_node);
            return true;
        });

    bitsim::runtime::DiffDriveRunner::Options options;
    options.duration = 2.5;
    runner.run(bridge, options);

    EXPECT_GT(bridge.n_commands(), 0u);
    EXPECT_DOUBLE_EQ(v_at_1_5, 0.3);
    // No command for longer than the timeout: stopped
    EXPECT_DOUBLE_EQ(robot.v_, 0.0);

    ASSERT_FALSE(odometry.empty());
    EXPECT_EQ(odometry.back().header.frame_id, "odom");
    EXPECT_EQ(odometry.back().child_frame_id, "base_link");
    EXPECT_GT(odometry.back().pose.pose.position.x, 0.1);
    // While it drove, the odometry's speed was the command
    bool saw_speed = false;
    for (const auto &o : odometry)
    {
        saw_speed = saw_speed || std::abs(o.twist.twist.linear.x - 0.3) < 1e-6;
    }
    EXPECT_TRUE(saw_speed);

    // The messages carry the simulation's time
    ASSERT_FALSE(clock_messages.empty());
    EXPECT_LE(clock_messages.back().clock.sec, 2);
    EXPECT_GT(n_tf, 0u);
    EXPECT_EQ(n_static_tf, 1u);

    ASSERT_FALSE(temperatures.empty());
    EXPECT_FLOAT_EQ(temperatures.back().data.at(0), 21.5f);
    // 10 Hz for 2.5 s: at most 26 readings
    EXPECT_LE(temperatures.size(), 26u);
}

TEST_F(TestBridge, PublishesALidarAsALaserScan)
{
    const double pi = 3.14159265358979323846;
    FakeRobot robot;
    auto lidar = std::make_shared<bitsim::sensors::LidarSensor>(
        std::make_shared<FakeLidarBackend>(), "Lidar");
    lidar->set_update_rate(10.0);
    lidar->init();
    robot.sensors_.add(lidar);

    bitsim_ros2::SensorInfo info;
    info.type = "lidar";
    info.topic = "lidar";
    info.frame_id = "lidar_link";
    info.position = {0.2, 0.0, 0.235};
    info.yaw = 0.5 * pi;
    info.min_range = 0.15;
    info.max_range = 12.0;

    auto bridge_node = std::make_shared<rclcpp::Node>("bitsim_lidar_bridge_under_test");
    bitsim_ros2::DiffDriveBridge bridge(bridge_node, {{"Lidar", info}});

    auto test_node = std::make_shared<rclcpp::Node>("bitsim_lidar_bridge_tester");
    std::vector<sensor_msgs::msg::LaserScan> scans;
    double static_yaw = 0.0;
    auto scan_sub = test_node->create_subscription<sensor_msgs::msg::LaserScan>(
        "lidar", rclcpp::SensorDataQoS(),
        [&](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { scans.push_back(*m); });
    auto static_tf_sub = test_node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(10).transient_local(),
        [&](tf2_msgs::msg::TFMessage::ConstSharedPtr m)
        {
            for (const auto &t : m->transforms)
            {
                if (t.child_frame_id == "lidar_link")
                {
                    static_yaw = 2.0 * std::atan2(t.transform.rotation.z, t.transform.rotation.w);
                }
            }
        });

    bitsim::runtime::SimulationClock clock(
        0.01, [](real_t) {}, 1.0);
    bitsim::runtime::DiffDriveRunner runner(clock, robot);
    runner.add_observer(bridge.observer());
    runner.add_observer(
        [&](real_t, bitsim::runtime::DiffDriveIO &)
        {
            rclcpp::spin_some(test_node);
            return true;
        });
    bitsim::runtime::DiffDriveRunner::Options options;
    options.duration = 1.5;
    runner.run(bridge, options);

    ASSERT_FALSE(scans.empty());
    const auto &scan = scans.back();
    EXPECT_EQ(scan.header.frame_id, "lidar_link");
    // The beams start half a circle before the lidar's yaw, in bitsim's chassis frame; in the
    // lidar's own frame, which the static transform turns by the yaw, they start at -pi
    EXPECT_NEAR(scan.angle_min, -pi, 1e-6);
    EXPECT_NEAR(scan.angle_increment, 0.5 * pi, 1e-6);
    EXPECT_NEAR(static_yaw, 0.5 * pi, 1e-9);
    EXPECT_NEAR(scan.scan_time, 0.1, 1e-6);
    ASSERT_EQ(scan.ranges.size(), 4u);
    EXPECT_FLOAT_EQ(scan.ranges[0], 1.25f);
    EXPECT_TRUE(std::isinf(scan.ranges[1]));
    EXPECT_TRUE(std::isnan(scan.ranges[2]));
    EXPECT_FLOAT_EQ(scan.ranges[3], 2.5f);
    // 10 Hz for 1.5 s: at most 16 scans
    EXPECT_LE(scans.size(), 16u);
}

} // namespace
