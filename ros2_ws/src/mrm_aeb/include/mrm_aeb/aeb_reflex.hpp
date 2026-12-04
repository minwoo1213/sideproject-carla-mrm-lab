#pragma once
// aeb_reflex.hpp — NO ROS/CARLA includes
namespace mrm {
struct CollisionRisk { bool obstacle_present = false; float distance_m = 1e9f; float ttc_s = 1e9f; };
struct Cmd { float v = 0.0f; float w = 0.0f; };
struct AebCfg { float ttc_threshold = 1.5f; float min_dist = 3.0f; };

Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg);
}  // namespace mrm
