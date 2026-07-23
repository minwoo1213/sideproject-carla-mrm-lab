#pragma once
namespace mrm {
enum class AdsMode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY };
enum class FaultClass { NONE, SENSOR, COMMS };
struct Cmd { double v; double w; };
struct ArbiterConfig {
  double max_decel;          // m/s^2
  double max_jerk;           // m/s^3
  double comms_continue_sec; // deferred-stop window for comms loss
};
class Arbiter {
 public:
  explicit Arbiter(ArbiterConfig cfg) : cfg_(cfg) {}
  Cmd step(AdsMode mode, FaultClass fc, Cmd nominal,
           double current_speed, double dt, double time_in_mrm_sec);
 private:
  Cmd brake(Cmd nominal, double current_speed, double dt);
  ArbiterConfig cfg_;
  double applied_decel_ = 0.0;  // ramps up, jerk-limited
};
}  // namespace mrm
