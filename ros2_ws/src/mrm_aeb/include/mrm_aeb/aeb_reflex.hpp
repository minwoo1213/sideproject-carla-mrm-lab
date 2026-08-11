#pragma once
// aeb_reflex.hpp — NO ROS/CARLA includes
#include <cstdint>
namespace mrm {
struct CollisionRisk {   // mirrors mrm_msgs/CollisionRisk (node translates)
  bool obstacle_present = false;
  float distance_m = 1e9f;
  float ttc_s = 1e9f;
  float closing_speed_mps = 0.0f;
  uint8_t obstacle_class = 0;   // 0=UNKNOWN 1=VEHICLE 2=VRU 3=STATIC
};
struct Cmd { float v = 0.0f; float w = 0.0f; };
struct AebCfg { float ttc_threshold[4]; float min_dist[4]; };   // indexed by obstacle_class

Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg);
}  // namespace mrm
