#include "bitsim_ros2/world.h"

#include <gtest/gtest.h>

#include <chrono/physics/ChSystemNSC.h>

#include <cmath>
#include <stdexcept>
#include <string>

namespace
{

const std::string WORLDS = std::string(BITSIM_ROS2_SOURCE_DIR) + "/worlds";

TEST(TestWorld, TheRoom)
{
    const auto world = bitsim_ros2::World::load(WORLDS + "/room.json");
    ASSERT_EQ(world.boxes().size(), 6u);
    EXPECT_EQ(world.boxes()[0].name, "north wall");
    EXPECT_DOUBLE_EQ(world.boxes()[0].position[1], 2.05);
    EXPECT_NEAR(world.boxes()[5].yaw, 30.0 * 3.14159265358979323846 / 180.0, 1e-12);
    EXPECT_DOUBLE_EQ(world.start().x, 0.0);

    // A plain floor
    EXPECT_GT(world.floor()->reflectance(1.0, 1.0), 0.8);

    chrono::ChSystemNSC system;
    world.add_to(system);
    EXPECT_EQ(system.GetBodies().size(), 7u); // the ground and the boxes
}

TEST(TestWorld, TheTrackHasALineOnItsFloor)
{
    const auto world = bitsim_ros2::World::load(WORLDS + "/track.json");
    EXPECT_TRUE(world.boxes().empty());
    EXPECT_DOUBLE_EQ(world.start().x, -0.5);
    EXPECT_DOUBLE_EQ(world.start().y, -0.8);

    const auto floor = world.floor();
    EXPECT_NEAR(floor->width(), 5.6, 1e-12);
    EXPECT_LT(floor->reflectance(0.0, -0.8), 0.2); // on the bottom straight
    EXPECT_LT(floor->reflectance(1.8, 0.0), 0.2);  // on the right half circle
    EXPECT_GT(floor->reflectance(0.0, 0.0), 0.8);  // inside
}

TEST(TestWorld, RejectsBadBoxes)
{
    const auto j = nlohmann::json::parse(R"({"boxes": [{"name": "flat", "size": [1, 0, 1]}]})");
    EXPECT_THROW(bitsim_ros2::World::from_json(j), std::invalid_argument);
    EXPECT_THROW(bitsim_ros2::World::load(WORLDS + "/missing.json"), std::runtime_error);
}

} // namespace
