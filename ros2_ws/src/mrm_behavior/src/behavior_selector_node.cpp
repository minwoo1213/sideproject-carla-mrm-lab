#include <rclcpp/rclcpp.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include <mrm_msgs/msg/odd_context.hpp>
#include <mrm_msgs/msg/mrm_maneuver.hpp>
#include <std_msgs/msg/float32.hpp>
#include "mrm_behavior/behavior_policy.hpp"
#include <cstdint>

// Compile-time lock: mrm::Mode / mrm::FaultClass / mrm::Maneuver are plain
// enums that get static_cast to/from the mrm_msgs wire fields below (see the
// /ads_mode subscription and publish_maneuver() in BehaviorSelectorNode). If
// any enum's ordering/values ever drift from the message's constants, these
// fail to compile instead of silently selecting the WRONG maneuver at runtime.
static_assert(static_cast<uint8_t>(mrm::Mode::NOMINAL) == mrm_msgs::msg::AdsMode::NOMINAL,
              "mrm::Mode::NOMINAL must match mrm_msgs::msg::AdsMode::NOMINAL");
static_assert(static_cast<uint8_t>(mrm::Mode::DEGRADED) == mrm_msgs::msg::AdsMode::DEGRADED,
              "mrm::Mode::DEGRADED must match mrm_msgs::msg::AdsMode::DEGRADED");
static_assert(static_cast<uint8_t>(mrm::Mode::MRM) == mrm_msgs::msg::AdsMode::MRM,
              "mrm::Mode::MRM must match mrm_msgs::msg::AdsMode::MRM");
static_assert(static_cast<uint8_t>(mrm::Mode::MRC) == mrm_msgs::msg::AdsMode::MRC,
              "mrm::Mode::MRC must match mrm_msgs::msg::AdsMode::MRC");
static_assert(static_cast<uint8_t>(mrm::Mode::RECOVERY) == mrm_msgs::msg::AdsMode::RECOVERY,
              "mrm::Mode::RECOVERY must match mrm_msgs::msg::AdsMode::RECOVERY");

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

static_assert(static_cast<uint8_t>(mrm::Maneuver::NONE) == mrm_msgs::msg::MrmManeuver::NONE,
              "mrm::Maneuver::NONE must match mrm_msgs::msg::MrmManeuver::NONE");
static_assert(static_cast<uint8_t>(mrm::Maneuver::PROMPT_STOP) == mrm_msgs::msg::MrmManeuver::PROMPT_STOP,
              "mrm::Maneuver::PROMPT_STOP must match mrm_msgs::msg::MrmManeuver::PROMPT_STOP");
static_assert(static_cast<uint8_t>(mrm::Maneuver::DEFERRED_TO_SAFE_POINT) == mrm_msgs::msg::MrmManeuver::DEFERRED_TO_SAFE_POINT,
              "mrm::Maneuver::DEFERRED_TO_SAFE_POINT must match mrm_msgs::msg::MrmManeuver::DEFERRED_TO_SAFE_POINT");
static_assert(static_cast<uint8_t>(mrm::Maneuver::CLEAR_CONFLICT_ZONE) == mrm_msgs::msg::MrmManeuver::CLEAR_CONFLICT_ZONE,
              "mrm::Maneuver::CLEAR_CONFLICT_ZONE must match mrm_msgs::msg::MrmManeuver::CLEAR_CONFLICT_ZONE");
static_assert(static_cast<uint8_t>(mrm::Maneuver::EMERGENCY_STOP) == mrm_msgs::msg::MrmManeuver::EMERGENCY_STOP,
              "mrm::Maneuver::EMERGENCY_STOP must match mrm_msgs::msg::MrmManeuver::EMERGENCY_STOP");
static_assert(static_cast<uint8_t>(mrm::Maneuver::LIMP_TO_SAFE_EXIT) == mrm_msgs::msg::MrmManeuver::LIMP_TO_SAFE_EXIT,
              "mrm::Maneuver::LIMP_TO_SAFE_EXIT must match mrm_msgs::msg::MrmManeuver::LIMP_TO_SAFE_EXIT");
static_assert(static_cast<uint8_t>(mrm::Maneuver::CREEP_TO_SHOULDER_EDGE) == mrm_msgs::msg::MrmManeuver::CREEP_TO_SHOULDER_EDGE,
              "mrm::Maneuver::CREEP_TO_SHOULDER_EDGE must match mrm_msgs::msg::MrmManeuver::CREEP_TO_SHOULDER_EDGE");
static_assert(static_cast<uint8_t>(mrm::Maneuver::REDUCED_SPEED_CONTINUE) == mrm_msgs::msg::MrmManeuver::REDUCED_SPEED_CONTINUE,
              "mrm::Maneuver::REDUCED_SPEED_CONTINUE must match mrm_msgs::msg::MrmManeuver::REDUCED_SPEED_CONTINUE");

// Thin wrapper around mrm::select_maneuver (the pure decision cascade, Task 2):
// caches the latest /ads_mode, /odd_context and /carla/ego_speed samples,
// assembles a mrm::BehaviorContext from them + the odd.yaml policy flags, and
// republishes /mrm_maneuver on EVERY /ads_mode or /odd_context update (i.e. at
// the mode/context update rate -- there is no independent timer, since a
// selector decision is only ever meaningful in response to one of those two
// inputs changing).
class BehaviorSelectorNode : public rclcpp::Node {
 public:
  BehaviorSelectorNode() : rclcpp::Node("behavior_selector") {
    cfg_.junction_clear_margin_m =
        static_cast<float>(declare_parameter<double>("junction_clear_margin_m", 8.0));
    comms_critical_ = declare_parameter<bool>("comms_critical", false);
    sensor_redundancy_ = declare_parameter<bool>("sensor_redundancy", false);
    prefer_shoulder_ = declare_parameter<bool>("prefer_shoulder", false);
    seek_safe_exit_ = declare_parameter<bool>("seek_safe_exit", false);
    odd_min_speed_mps_ = declare_parameter<double>("odd_min_speed_mps", 0.0);
    odd_max_speed_mps_ = declare_parameter<double>("odd_max_speed_mps", 12.0);
    odd_context_timeout_sec_ = declare_parameter<double>("odd_context_timeout_sec", 1.0);

    pub_ = create_publisher<mrm_msgs::msg::MrmManeuver>("/mrm_maneuver", 10);
    sub_mode_ = create_subscription<mrm_msgs::msg::AdsMode>(
        "/ads_mode", 10, [this](mrm_msgs::msg::AdsMode::SharedPtr m) {
          mode_ = m->mode;              // raw wire value; compared against message constants
          fault_class_ = m->fault_class;
          publish_maneuver();
        });
    sub_context_ = create_subscription<mrm_msgs::msg::OddContext>(
        "/odd_context", 10, [this](mrm_msgs::msg::OddContext::SharedPtr m) {
          in_junction_ = m->in_junction;
          dist_to_junction_m_ = m->dist_to_junction_m;
          dist_to_safe_stop_m_ = m->dist_to_safe_stop_m;
          shoulder_available_ = m->shoulder_available;
          lane_type_ = m->lane_type;
          last_context_sec_ = now().seconds();
          context_received_ = true;
          publish_maneuver();
        });
    sub_ego_speed_ = create_subscription<std_msgs::msg::Float32>(
        "/carla/ego_speed", 10, [this](std_msgs::msg::Float32::SharedPtr m) {
          ego_speed_ = m->data;         // no publish trigger: rate is mode/context-driven, not speed-driven
        });
  }

 private:
  void publish_maneuver() {
    mrm::BehaviorContext ctx;
    // Geometry, from the latest /odd_context.
    ctx.in_junction = in_junction_;
    ctx.dist_to_junction_m = dist_to_junction_m_;
    ctx.dist_to_safe_stop_m = dist_to_safe_stop_m_;
    ctx.shoulder_available = shoulder_available_;
    // Policy flags, from odd.yaml (static for the process lifetime).
    ctx.comms_critical = comms_critical_;
    ctx.prefer_shoulder = prefer_shoulder_;
    ctx.seek_safe_exit = seek_safe_exit_;
    ctx.sensor_redundancy = sensor_redundancy_;
    // Derived: freshness of /odd_context.
    ctx.context_valid = context_received_ &&
        (now().seconds() - last_context_sec_) <= odd_context_timeout_sec_;
    // Derived: in_odd = speed within [odd_min,odd_max] AND lane_type==DRIVING.
    const bool speed_in_range =
        ego_speed_ >= odd_min_speed_mps_ && ego_speed_ <= odd_max_speed_mps_;
    const bool lane_driving = lane_type_ == mrm_msgs::msg::OddContext::LANE_DRIVING;
    ctx.in_odd = speed_in_range && lane_driving;

    const mrm::Maneuver maneuver = mrm::select_maneuver(
        static_cast<mrm::Mode>(mode_), static_cast<mrm::FaultClass>(fault_class_), ctx, cfg_);

    mrm_msgs::msg::MrmManeuver out;
    out.header.stamp = now();
    out.maneuver = static_cast<uint8_t>(maneuver);
    pub_->publish(out);
  }

  // odd.yaml-derived config.
  mrm::BehaviorCfg cfg_{};
  bool comms_critical_ = false;
  bool sensor_redundancy_ = false;
  bool prefer_shoulder_ = false;
  bool seek_safe_exit_ = false;
  double odd_min_speed_mps_ = 0.0;
  double odd_max_speed_mps_ = 12.0;
  double odd_context_timeout_sec_ = 1.0;

  // Latest /ads_mode.
  uint8_t mode_ = mrm_msgs::msg::AdsMode::NOMINAL;
  uint8_t fault_class_ = mrm_msgs::msg::AdsMode::FC_NONE;

  // Latest /odd_context.
  bool in_junction_ = false;
  float dist_to_junction_m_ = -1.0f;
  float dist_to_safe_stop_m_ = -1.0f;
  bool shoulder_available_ = false;
  uint8_t lane_type_ = mrm_msgs::msg::OddContext::LANE_DRIVING;
  bool context_received_ = false;
  double last_context_sec_ = 0.0;

  // Latest /carla/ego_speed.
  double ego_speed_ = 0.0;

  rclcpp::Publisher<mrm_msgs::msg::MrmManeuver>::SharedPtr pub_;
  rclcpp::Subscription<mrm_msgs::msg::AdsMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<mrm_msgs::msg::OddContext>::SharedPtr sub_context_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_ego_speed_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorSelectorNode>());
  rclcpp::shutdown();
  return 0;
}
