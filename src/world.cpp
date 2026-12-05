#include "bitsim_ros2/world.h"

#include "bitsim/bitsim_consts.h"

#include <chrono/physics/ChBodyEasy.h>

#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <fstream>
#include <stdexcept>

namespace bitsim_ros2
{

namespace
{

std::array<real_t, 3> read_xyz(const nlohmann::json &j, const std::string &key,
                               const std::array<real_t, 3> &otherwise)
{
    if (!j.contains(key))
    {
        return otherwise;
    }
    const auto v = j.at(key).get<std::vector<real_t>>();
    if (v.size() != 3)
    {
        throw std::invalid_argument("World: " + key + " needs 3 values");
    }
    return {v[0], v[1], v[2]};
}

} // namespace

World World::load(const std::filesystem::path &filename)
{
    std::ifstream file(filename);
    if (!file)
    {
        throw std::runtime_error("World: cannot open " + filename.string());
    }
    return from_json(nlohmann::json::parse(file), filename.parent_path());
}

World World::from_json(const nlohmann::json &j, const std::filesystem::path &directory)
{
    World world;
    const auto floor = j.value("floor", nlohmann::json::object());
    world.friction_ = floor.value("friction", world.friction_);
    if (floor.contains("image"))
    {
        auto path = std::filesystem::path(floor.at("image").get<std::string>());
        if (path.is_relative())
        {
            path = directory / path;
        }
        const cv::Mat image = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
        if (image.empty())
        {
            throw std::runtime_error("World: cannot read the floor image " + path.string());
        }
        world.floor_ =
            std::make_shared<bitsim::sensors::FloorImage>(image, floor.at("width").get<real_t>());
    }
    else
    {
        // A plain floor, larger than any room in a world file
        world.floor_ =
            std::make_shared<bitsim::sensors::FloorImage>(bitsim::sensors::FloorImage::draw(
                20.0, 20.0, 0.05, [](real_t, real_t) { return false; }));
    }

    for (const auto &entry : j.value("boxes", nlohmann::json::array()))
    {
        Box box;
        box.name = entry.value("name", std::string());
        box.size = read_xyz(entry, "size", box.size);
        box.position = read_xyz(entry, "position", box.position);
        box.yaw = entry.value("yaw", 0.0) * bitsim::consts::maths::PI / 180.0;
        for (const real_t s : box.size)
        {
            if (!(s > 0.0))
            {
                throw std::invalid_argument("World: the box " + box.name +
                                            " needs a positive size");
            }
        }
        world.boxes_.push_back(box);
    }

    const auto start = j.value("start", nlohmann::json::object());
    world.start_.x = start.value("x", 0.0);
    world.start_.y = start.value("y", 0.0);
    world.start_.yaw = start.value("yaw", 0.0) * bitsim::consts::maths::PI / 180.0;
    return world;
}

void World::add_to(chrono::ChSystemNSC &system) const
{
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(static_cast<float>(friction_));
    material->SetRestitution(0.1f);

    auto ground = chrono_types::make_shared<chrono::ChBodyEasyBox>(40.0, 40.0, 0.1, 1000.0, false,
                                                                   true, material);
    ground->SetPos(chrono::ChVector3d(0.0, 0.0, -0.05));
    ground->SetFixed(true);
    system.Add(ground);

    for (const auto &box : boxes_)
    {
        auto body = chrono_types::make_shared<chrono::ChBodyEasyBox>(
            box.size[0], box.size[1], box.size[2], 1000.0, true, true, material);
        body->SetPos(chrono::ChVector3d(box.position[0], box.position[1], box.position[2]));
        body->SetRot(chrono::QuatFromAngleZ(box.yaw));
        body->SetFixed(true);
        system.Add(body);
    }
}

} // namespace bitsim_ros2
