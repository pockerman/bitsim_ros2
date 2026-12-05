#ifndef BITSIM_ROS2_WORLD_H
#define BITSIM_ROS2_WORLD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/downward_camera.h"

#include <chrono/physics/ChSystemNSC.h>

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace bitsim_ros2
{

using bitsim::real_t;

///
/// @brief Where the robot is when the simulation starts [m, m, rad]
///
struct StartPose
{
    real_t x{0.0};
    real_t y{0.0};
    real_t yaw{0.0};
};

///
/// @brief A fixed box: a wall or an obstacle
///
struct Box
{
    std::string name;
    std::array<real_t, 3> size{1.0, 1.0, 1.0};     // along x, y, z [m]
    std::array<real_t, 3> position{0.0, 0.0, 0.5}; // of its centre [m]
    real_t yaw{0.0};                               // [rad]
};

///
/// @brief The world the robot drives in, from a world file: a floor, fixed boxes, and where the
/// robot starts
///
/// @details A world file is JSON:
/// @code
/// {
///   "floor": {"friction": 0.8, "image": "track.png", "width": 4.0},
///   "boxes": [{"name": "north wall", "size": [6.2, 0.1, 0.4], "position": [0, 2.05, 0.2]}],
///   "start": {"x": 0.0, "y": 0.0, "yaw": 0.0}
/// }
/// @endcode
/// The floor's image, if it has one, is what the robot's camera and infrared elements see: a
/// picture width metres wide, centred on the origin, relative to the world file. Without one the
/// floor is plain light grey. "yaw" of a box is in degrees, as in robot files.
///
class World
{
  public:
    static World load(const std::filesystem::path &filename);
    static World from_json(const nlohmann::json &j, const std::filesystem::path &directory = {});

    ///
    /// @brief Add the ground and the boxes to a system
    ///
    void add_to(chrono::ChSystemNSC &system) const;

    const std::vector<Box> &boxes() const noexcept { return boxes_; }
    const StartPose &start() const noexcept { return start_; }
    real_t friction() const noexcept { return friction_; }

    ///
    /// @brief The image of the floor, plain if the world file gives none
    ///
    std::shared_ptr<bitsim::sensors::FloorImage> floor() const { return floor_; }

  private:
    std::vector<Box> boxes_;
    StartPose start_;
    real_t friction_{0.8};
    std::shared_ptr<bitsim::sensors::FloorImage> floor_;
};

} // namespace bitsim_ros2

#endif // BITSIM_ROS2_WORLD_H
