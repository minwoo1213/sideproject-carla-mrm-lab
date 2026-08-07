#pragma once
namespace mrm {
enum class HealthStatus { OK, SUSPECT, LOST };
enum class AdsMode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY };
enum class FaultClass { NONE, SENSOR, COMMS,
                        LOCALIZATION_LOSS, PLANNING_FAILURE, CONTROL_ACTUATOR_FAULT,
                        COMPUTE_POWER_FAULT, MAP_MISMATCH, PREDICTION_FAILURE };
                        // values 0..8 mirror mrm_msgs::msg::AdsMode::FC_* (see
                        // static_assert locks in mode_manager_node.cpp)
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
