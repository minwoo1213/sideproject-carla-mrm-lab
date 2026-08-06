#pragma once
// arbiter.hpp — pure safety-actuation core. NO ROS/CARLA includes.
namespace mrm {

// Mirror of mrm_msgs/MrmManeuver constants (values 0..7). The pure arbiter
// stays decoupled from the message package; arbiter_node.cpp locks this enum
// to the wire constants with static_assert at the translation point.
enum class Maneuver {
  NONE = 0,
  PROMPT_STOP = 1,
  DEFERRED_TO_SAFE_POINT = 2,
  CLEAR_CONFLICT_ZONE = 3,
  EMERGENCY_STOP = 4,
  LIMP_TO_SAFE_EXIT = 5,
  CREEP_TO_SHOULDER_EDGE = 6,
  REDUCED_SPEED_CONTINUE = 7,
};

struct Cmd { double v; double w; };

// Per-maneuver actuation profile (from config/arbiter.yaml).
struct ManeuverCfg {
  double max_decel;        // m/s^2   PROMPT_STOP jerk-limited decel ceiling
  double max_jerk;         // m/s^3   PROMPT_STOP jerk cap
  double emergency_decel;  // m/s^2   EMERGENCY_STOP decel (no jerk cap)
  double reduced_speed;    // m/s     REDUCED / DEFERRED / LIMP continue speed
  double clear_speed;      // m/s     CLEAR_CONFLICT_ZONE speed
  double creep_speed;      // m/s     CREEP_TO_SHOULDER_EDGE speed
  double creep_lateral_w;  // rad/s   CREEP steering command (lateral nudge)
};

// Maps a selected maneuver + nominal command to an actuated command. Every
// non-NONE maneuver obeys the non-re-acceleration invariant (commanded
// v = min(profile_target, v_cur)), so speed is monotone non-increasing;
// stops ramp down via the jerk-limited brake() helper.
class Arbiter {
 public:
  explicit Arbiter(ManeuverCfg cfg) : cfg_(cfg) {}
  Cmd step(Maneuver m, Cmd nominal, double v_cur, double dt);

 private:
  Cmd brake(Cmd nominal, double v_cur, double dt);
  ManeuverCfg cfg_;
  double applied_decel_ = 0.0;  // PROMPT_STOP decel, ramps up jerk-limited
};

}  // namespace mrm
