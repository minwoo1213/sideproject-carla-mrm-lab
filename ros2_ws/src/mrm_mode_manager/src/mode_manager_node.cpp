#include <rclcpp/rclcpp.hpp>
#include <mrm_msgs/msg/health.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>
#include "mrm_mode_manager/mode_manager_fsm.hpp"
#include <cmath>
#include <map>
#include <string>

// Compile-time lock: mrm::AdsMode / mrm::FaultClass are plain enums that get
// static_cast<uint8_t>'d onto the wire as mrm_msgs::msg::AdsMode fields (see
// publish() below). If either enum's ordering/values ever drift from the
// message's constants, these fail to compile instead of silently corrupting
// the safety-critical mode/fault-class encoding at runtime.
static_assert(static_cast<uint8_t>(mrm::AdsMode::NOMINAL) == mrm_msgs::msg::AdsMode::NOMINAL,
              "mrm::AdsMode::NOMINAL must match mrm_msgs::msg::AdsMode::NOMINAL");
static_assert(static_cast<uint8_t>(mrm::AdsMode::DEGRADED) == mrm_msgs::msg::AdsMode::DEGRADED,
              "mrm::AdsMode::DEGRADED must match mrm_msgs::msg::AdsMode::DEGRADED");
static_assert(static_cast<uint8_t>(mrm::AdsMode::MRM) == mrm_msgs::msg::AdsMode::MRM,
              "mrm::AdsMode::MRM must match mrm_msgs::msg::AdsMode::MRM");
static_assert(static_cast<uint8_t>(mrm::AdsMode::MRC) == mrm_msgs::msg::AdsMode::MRC,
              "mrm::AdsMode::MRC must match mrm_msgs::msg::AdsMode::MRC");
static_assert(static_cast<uint8_t>(mrm::AdsMode::RECOVERY) == mrm_msgs::msg::AdsMode::RECOVERY,
              "mrm::AdsMode::RECOVERY must match mrm_msgs::msg::AdsMode::RECOVERY");

static_assert(static_cast<uint8_t>(mrm::FaultClass::NONE) == mrm_msgs::msg::AdsMode::FC_NONE,
              "mrm::FaultClass::NONE must match mrm_msgs::msg::AdsMode::FC_NONE");
static_assert(static_cast<uint8_t>(mrm::FaultClass::SENSOR) == mrm_msgs::msg::AdsMode::FC_SENSOR,
              "mrm::FaultClass::SENSOR must match mrm_msgs::msg::AdsMode::FC_SENSOR");
static_assert(static_cast<uint8_t>(mrm::FaultClass::COMMS) == mrm_msgs::msg::AdsMode::FC_COMMS,
              "mrm::FaultClass::COMMS must match mrm_msgs::msg::AdsMode::FC_COMMS");
static_assert(static_cast<uint8_t>(mrm::FaultClass::LOCALIZATION_LOSS) == mrm_msgs::msg::AdsMode::FC_LOCALIZATION_LOSS,
              "mrm::FaultClass::LOCALIZATION_LOSS must match mrm_msgs::msg::AdsMode::FC_LOCALIZATION_LOSS");
static_assert(static_cast<uint8_t>(mrm::FaultClass::PLANNING_FAILURE) == mrm_msgs::msg::AdsMode::FC_PLANNING_FAILURE,
              "mrm::FaultClass::PLANNING_FAILURE must match mrm_msgs::msg::AdsMode::FC_PLANNING_FAILURE");
static_assert(static_cast<uint8_t>(mrm::FaultClass::CONTROL_ACTUATOR_FAULT) == mrm_msgs::msg::AdsMode::FC_CONTROL_ACTUATOR_FAULT,
              "mrm::FaultClass::CONTROL_ACTUATOR_FAULT must match mrm_msgs::msg::AdsMode::FC_CONTROL_ACTUATOR_FAULT");
static_assert(static_cast<uint8_t>(mrm::FaultClass::COMPUTE_POWER_FAULT) == mrm_msgs::msg::AdsMode::FC_COMPUTE_POWER_FAULT,
              "mrm::FaultClass::COMPUTE_POWER_FAULT must match mrm_msgs::msg::AdsMode::FC_COMPUTE_POWER_FAULT");
static_assert(static_cast<uint8_t>(mrm::FaultClass::MAP_MISMATCH) == mrm_msgs::msg::AdsMode::FC_MAP_MISMATCH,
              "mrm::FaultClass::MAP_MISMATCH must match mrm_msgs::msg::AdsMode::FC_MAP_MISMATCH");
static_assert(static_cast<uint8_t>(mrm::FaultClass::PREDICTION_FAILURE) == mrm_msgs::msg::AdsMode::FC_PREDICTION_FAILURE,
              "mrm::FaultClass::PREDICTION_FAILURE must match mrm_msgs::msg::AdsMode::FC_PREDICTION_FAILURE");

class ModeManagerNode : public rclcpp::Node {
 public:
  ModeManagerNode() : rclcpp::Node("mode_manager") {
    stop_speed_eps_ = declare_parameter<double>("stop_speed_eps", 0.05);
    // speed_source selects which signal feeds vehicle_stopped:
    //   "cmd"       -> /cmd Twist.linear.x (default; the synthetic + remote-ops
    //                  pipelines have no /carla/ego_speed and MUST keep using it).
    //   "ego_speed" -> /carla/ego_speed Float32 (the CARLA pipeline passes this
    //                  so vehicle_stopped reflects the REAL simulated ego speed).
    speed_source_ = declare_parameter<std::string>("speed_source", "cmd");
    pub_ = create_publisher<mrm_msgs::msg::AdsMode>("/ads_mode", 10);
    sub_health_ = create_subscription<mrm_msgs::msg::Health>(
        "/health", 20, [this](mrm_msgs::msg::Health::SharedPtr m) { on_health(*m); });
    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd", 10, [this](geometry_msgs::msg::Twist::SharedPtr c) {
          last_speed_ = c->linear.x;
          cmd_received_ = true;
        });
    sub_ego_speed_ = create_subscription<std_msgs::msg::Float32>(
        "/carla/ego_speed", 10, [this](std_msgs::msg::Float32::SharedPtr m) {
          ego_speed_ = m->data;
          ego_speed_received_ = true;
        });
  }
 private:
  static mrm::HealthStatus to_status(uint8_t s) {
    return s == mrm_msgs::msg::Health::LOST ? mrm::HealthStatus::LOST
         : s == mrm_msgs::msg::Health::SUSPECT ? mrm::HealthStatus::SUSPECT
         : mrm::HealthStatus::OK;
  }
  static mrm::FaultClass fc_of(const std::string& src) {
    return src == "comms" ? mrm::FaultClass::COMMS : mrm::FaultClass::SENSOR;
  }
  void on_health(const mrm_msgs::msg::Health& m) {
    latest_[m.source] = to_status(m.status);
    // worst across sources
    mrm::HealthStatus worst = mrm::HealthStatus::OK;
    mrm::FaultClass fc = mrm::FaultClass::NONE;
    for (auto& [src, st] : latest_) {
      if (static_cast<int>(st) > static_cast<int>(worst)) { worst = st; fc = fc_of(src); }
    }
    // Fail-safe gate preserved regardless of source: with no speed sample yet
    // received (have_v == false) the vehicle is NEVER declared stopped, so the
    // FSM cannot latch MRC on an unproven "we're stopped" assumption.
    double v;
    bool have_v;
    if (speed_source_ == "ego_speed") {
      v = ego_speed_;
      have_v = ego_speed_received_;
    } else {
      v = last_speed_;
      have_v = cmd_received_;
    }
    const bool stopped = have_v && std::abs(v) < stop_speed_eps_;
    fsm_.update(worst, fc, stopped);
    publish();
  }
  void publish() {
    mrm_msgs::msg::AdsMode a;
    a.header.stamp = now();
    a.mode = static_cast<uint8_t>(fsm_.mode());        // enum order matches msg constants
    a.fault_class = static_cast<uint8_t>(fsm_.fault_class());
    pub_->publish(a);
  }
  mrm::ModeManagerFsm fsm_;
  std::map<std::string, mrm::HealthStatus> latest_;
  double last_speed_ = 0.0, stop_speed_eps_ = 0.05;
  double ego_speed_ = 0.0;
  bool cmd_received_ = false;
  bool ego_speed_received_ = false;
  std::string speed_source_ = "cmd";
  rclcpp::Publisher<mrm_msgs::msg::AdsMode>::SharedPtr pub_;
  rclcpp::Subscription<mrm_msgs::msg::Health>::SharedPtr sub_health_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_ego_speed_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ModeManagerNode>());
  rclcpp::shutdown();
  return 0;
}
