#include "mrm_mode_manager/mode_manager_fsm.hpp"
namespace mrm {
void ModeManagerFsm::update(HealthStatus worst, FaultClass fc, bool vehicle_stopped) {
  switch (mode_) {
    case AdsMode::NOMINAL:
      if (worst == HealthStatus::LOST) { mode_ = AdsMode::MRM; fault_ = fc; }
      else if (worst == HealthStatus::SUSPECT) { mode_ = AdsMode::DEGRADED; fault_ = fc; }
      break;
    case AdsMode::DEGRADED:
      if (worst == HealthStatus::LOST) { mode_ = AdsMode::MRM; fault_ = fc; }
      else if (worst == HealthStatus::OK) { mode_ = AdsMode::NOMINAL; fault_ = FaultClass::NONE; }
      break;
    case AdsMode::MRM:                       // COMMIT: no revert on recovery
      if (vehicle_stopped) mode_ = AdsMode::MRC;
      break;
    case AdsMode::MRC:
    case AdsMode::RECOVERY:
      break;                                 // terminal for MVP
  }
}
}  // namespace mrm
