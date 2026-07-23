#pragma once
namespace mrm {
enum class HealthStatus { OK, SUSPECT, LOST };
enum class AdsMode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY };
enum class FaultClass { NONE, SENSOR, COMMS };
class ModeManagerFsm {
 public:
  void update(HealthStatus worst, FaultClass fc, bool vehicle_stopped);
  AdsMode mode() const { return mode_; }
  FaultClass fault_class() const { return fault_; }
 private:
  AdsMode mode_ = AdsMode::NOMINAL;
  FaultClass fault_ = FaultClass::NONE;
};
}  // namespace mrm
