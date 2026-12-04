#include "mrm_arbiter/arbiter.hpp"
#include <algorithm>
namespace mrm {

// Jerk-limited ramp toward a full stop: applied_decel_ climbs by max_jerk*dt
// each step (capped at max_decel), so braking eases in instead of slamming.
Cmd Arbiter::brake(Cmd nominal, double v_cur, double dt) {
  applied_decel_ = std::min(cfg_.max_decel, applied_decel_ + cfg_.max_jerk * dt);
  const double v = std::max(0.0, v_cur - applied_decel_ * dt);
  return Cmd{v, nominal.w};  // keep steering to hold the lane while stopping
}

Cmd Arbiter::step(Maneuver m, Cmd nominal, double v_cur, double dt) {
  switch (m) {
    case Maneuver::NONE:
      applied_decel_ = 0.0;  // reset the jerk ramp; drive nominally
      return nominal;
    case Maneuver::REDUCED_SPEED_CONTINUE:
    case Maneuver::DEFERRED_TO_SAFE_POINT:
    case Maneuver::LIMP_TO_SAFE_EXIT:
      // Continue toward a safe point at a reduced pace, never re-accelerating.
      return Cmd{std::min(cfg_.reduced_speed, v_cur), nominal.w};
    case Maneuver::CLEAR_CONFLICT_ZONE:
      return Cmd{std::min(cfg_.clear_speed, v_cur), nominal.w};
    case Maneuver::CREEP_TO_SHOULDER_EDGE:
      // Crawl to the shoulder edge with a fixed lateral nudge.
      return Cmd{std::min(cfg_.creep_speed, v_cur), cfg_.creep_lateral_w};
    case Maneuver::PROMPT_STOP:
      return brake(nominal, v_cur, dt);
    case Maneuver::EMERGENCY_STOP:
      // Hard stop: full emergency_decel, no jerk cap, clamped at zero.
      return Cmd{std::max(0.0, v_cur - cfg_.emergency_decel * dt), nominal.w};
  }
  return Cmd{0.0, 0.0};  // unreachable; fail safe to a full stop
}

}  // namespace mrm
