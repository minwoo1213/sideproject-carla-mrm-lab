#include "mrm_behavior/behavior_policy.hpp"
namespace mrm {
Maneuver select_maneuver(Mode mode, FaultClass fc,
                         const BehaviorContext& c, const BehaviorCfg& cfg) {
  if (mode == Mode::NOMINAL || mode == Mode::MRC || mode == Mode::RECOVERY)
    return Maneuver::NONE;                                  // arbiter handles nominal / full stop
  if (mode == Mode::DEGRADED) {
    if (c.sensor_redundancy && c.seek_safe_exit && c.dist_to_safe_stop_m >= 0.0f) return Maneuver::LIMP_TO_SAFE_EXIT;
    return Maneuver::REDUCED_SPEED_CONTINUE;
  }
  // mode == MRM — priority cascade (first match wins)
  if (!c.context_valid) return Maneuver::PROMPT_STOP;                                   // no-context fallback
  if (c.in_junction ||
      (c.dist_to_junction_m >= 0.0f && c.dist_to_junction_m < cfg.junction_clear_margin_m))
    return Maneuver::CLEAR_CONFLICT_ZONE;                                               // P1 position hazard
  if (!c.in_odd) return Maneuver::EMERGENCY_STOP;                                       // P2 ODD exit
  if (fc == FaultClass::COMMS && c.comms_critical) return Maneuver::PROMPT_STOP;        // P3 escalate
  if (fc == FaultClass::COMMS && c.dist_to_safe_stop_m >= 0.0f)                         // P4 deferred
    return (c.shoulder_available && c.prefer_shoulder)
             ? Maneuver::CREEP_TO_SHOULDER_EDGE : Maneuver::DEFERRED_TO_SAFE_POINT;
  if (fc == FaultClass::COMMS) return Maneuver::PROMPT_STOP;                            // P5 no safe point
  if (fc == FaultClass::SENSOR)                                                        // P6 sensor
    return (c.shoulder_available && c.prefer_shoulder)
             ? Maneuver::CREEP_TO_SHOULDER_EDGE : Maneuver::PROMPT_STOP;
  return Maneuver::EMERGENCY_STOP;                                                      // P7 safety net
}
}  // namespace mrm
