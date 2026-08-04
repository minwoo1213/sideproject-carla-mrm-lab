#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include <mrm_msgs/msg/mrm_maneuver.hpp>
#include "mrm_arbiter/arbiter.hpp"
#include <cstdint>

// Compile-time lock: mrm::Maneuver is a plain enum that gets static_cast from
// mrm_msgs::msg::MrmManeuver's wire field (see the /mrm_maneuver subscription
// callback below) and selects the actuation profile the arbiter executes. If
// the enum's ordering/values ever drift from the message's constants, these
// fail to compile instead of silently dispatching the WRONG safety maneuver
// (e.g. treating an EMERGENCY_STOP as a REDUCED_SPEED_CONTINUE) at runtime.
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

class ArbiterNode : public rclcpp::Node {
 public:
  ArbiterNode()
      : rclcpp::Node("arbiter"),
        arbiter_(mrm::ManeuverCfg{
            declare_parameter<double>("max_decel", 3.0),
            declare_parameter<double>("max_jerk", 5.0),
            declare_parameter<double>("emergency_decel", 8.0),
            declare_parameter<double>("reduced_speed", 6.0),
            declare_parameter<double>("clear_speed", 4.0),
            declare_parameter<double>("creep_speed", 1.0),
            declare_parameter<double>("creep_lateral_w", 0.15)}) {
    const double hz = declare_parameter<double>("control_hz", 20.0);
    dt_ = 1.0 / hz;
    // Staleness window: if the behavior layer goes silent while we are in a
    // non-NOMINAL mode, fail safe by braking rather than coasting on a stale
    // (possibly NONE) maneuver.
    maneuver_timeout_sec_ = declare_parameter<double>("maneuver_timeout_sec", 0.5);

    pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_planned", 10);
    sub_maneuver_ = create_subscription<mrm_msgs::msg::MrmManeuver>(
        "/mrm_maneuver", 10, [this](mrm_msgs::msg::MrmManeuver::SharedPtr m) {
          maneuver_ = static_cast<mrm::Maneuver>(m->maneuver);
          last_maneuver_sec_ = now().seconds();
          maneuver_received_ = true;
        });
    sub_mode_ = create_subscription<mrm_msgs::msg::AdsMode>(
        "/ads_mode", 10, [this](mrm_msgs::msg::AdsMode::SharedPtr m) {
          mode_ = m->mode;  // raw wire value; compared against message constants
        });
    sub_nom_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_nominal", 10, [this](geometry_msgs::msg::Twist::SharedPtr t) {
          nominal_ = mrm::Cmd{t->linear.x, t->angular.z};
        });
    sub_ego_speed_ = create_subscription<std_msgs::msg::Float32>(
        "/carla/ego_speed", 10, [this](std_msgs::msg::Float32::SharedPtr m) {
          ego_speed_ = m->data;
          ego_speed_received_ = true;
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this]() { tick(); });
  }

 private:
  void tick() {
    mrm::Maneuver m = maneuver_;
    // Staleness guard: no fresh maneuver while degraded/failed => brake.
    const bool non_nominal = mode_ != mrm_msgs::msg::AdsMode::NOMINAL;
    const bool stale = !maneuver_received_ ||
                       (now().seconds() - last_maneuver_sec_) > maneuver_timeout_sec_;
    if (non_nominal && stale) {
      m = mrm::Maneuver::PROMPT_STOP;
    }
    // Prefer the REAL ego speed when a sensor feeds it (CARLA pipeline);
    // otherwise fall back to the last commanded speed (synthetic pipeline has
    // no /carla/ego_speed). Either way the non-re-accel clamp is well-defined.
    const double v_cur = ego_speed_received_ ? ego_speed_ : last_cmd_v_;
    mrm::Cmd out = arbiter_.step(m, nominal_, v_cur, dt_);
    last_cmd_v_ = out.v;
    geometry_msgs::msg::Twist msg;
    msg.linear.x = out.v;
    msg.angular.z = out.w;
    pub_->publish(msg);
  }

  mrm::Arbiter arbiter_;
  mrm::Maneuver maneuver_ = mrm::Maneuver::NONE;
  mrm::Cmd nominal_{0.0, 0.0};
  uint8_t mode_ = mrm_msgs::msg::AdsMode::NOMINAL;
  double dt_ = 0.05;
  double maneuver_timeout_sec_ = 0.5;
  double last_maneuver_sec_ = 0.0;
  double last_cmd_v_ = 0.0;
  double ego_speed_ = 0.0;
  bool maneuver_received_ = false;
  bool ego_speed_received_ = false;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<mrm_msgs::msg::MrmManeuver>::SharedPtr sub_maneuver_;
  rclcpp::Subscription<mrm_msgs::msg::AdsMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_nom_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_ego_speed_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArbiterNode>());
  rclcpp::shutdown();
  return 0;
}
