#pragma once
// behavior_policy.hpp — NO ROS/CARLA includes
namespace mrm {
enum class Mode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY };   // mirror AdsMode msg constants
enum class FaultClass { NONE, SENSOR, COMMS,
                        LOCALIZATION_LOSS, PLANNING_FAILURE, CONTROL_ACTUATOR_FAULT,
                        COMPUTE_POWER_FAULT, MAP_MISMATCH, PREDICTION_FAILURE };
                        // values 0..8 mirror mrm_msgs::msg::AdsMode::FC_* (see
                        // static_assert locks in behavior_selector_node.cpp)
enum class Maneuver { NONE, PROMPT_STOP, DEFERRED_TO_SAFE_POINT, CLEAR_CONFLICT_ZONE,
                      EMERGENCY_STOP, LIMP_TO_SAFE_EXIT, CREEP_TO_SHOULDER_EDGE,
                      REDUCED_SPEED_CONTINUE };   // values 0..7 mirror MrmManeuver
struct BehaviorContext {
  // geometric (from /odd_context)
  bool in_junction = false;
  float dist_to_junction_m = -1.0f;    // -1 = none
  float dist_to_safe_stop_m = -1.0f;   // -1 = none
  bool shoulder_available = false;
  // resolved policy (selector merges odd.yaml + odd_bounds)
  bool in_odd = true;
  bool comms_critical = false;
  bool prefer_shoulder = false;
  bool seek_safe_exit = false;
  bool sensor_redundancy = false;      // gates DEGRADED limp only
  bool context_valid = false;          // false => /odd_context stale/absent => fallback
};
struct BehaviorCfg { float junction_clear_margin_m = 8.0f; };

Maneuver select_maneuver(Mode mode, FaultClass fc,
                         const BehaviorContext& c, const BehaviorCfg& cfg);
}  // namespace mrm
