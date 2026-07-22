#include "mrm_arbiter/arbiter.hpp"
#include <algorithm>
namespace mrm {
Cmd Arbiter::brake(Cmd nominal, double current_speed, double dt) {
  applied_decel_ = std::min(cfg_.max_decel, applied_decel_ + cfg_.max_jerk * dt);
  const double v = std::max(0.0, current_speed - applied_decel_ * dt);
  return Cmd{v, nominal.w};   // keep steering to hold the lane
}
Cmd Arbiter::step(AdsMode mode, FaultClass fc, Cmd nominal,
                  double current_speed, double dt, double time_in_mrm_sec) {
  switch (mode) {
    case AdsMode::NOMINAL:
    case AdsMode::DEGRADED:
      applied_decel_ = 0.0;
      return nominal;
    case AdsMode::MRM:
      if (fc == FaultClass::COMMS && time_in_mrm_sec < cfg_.comms_continue_sec) {
        return nominal;                       // deferred stop: keep driving in-lane
      }
      return brake(nominal, current_speed, dt);
    case AdsMode::MRC:
    case AdsMode::RECOVERY:
      return Cmd{0.0, 0.0};
  }
  return Cmd{0.0, 0.0};
}
}  // namespace mrm
