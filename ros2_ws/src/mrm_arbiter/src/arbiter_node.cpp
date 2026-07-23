#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include "mrm_arbiter/arbiter.hpp"

// Compile-time lock: mrm::AdsMode / mrm::FaultClass are plain enums that get
// static_cast from mrm_msgs::msg::AdsMode's wire fields (see the /ads_mode
// subscription callback below) and drive the arbiter's braking logic. If
// either enum's ordering/values ever drift from the message's constants,
// these fail to compile instead of silently corrupting safety-critical mode
// dispatch (e.g. MRM/MRC braking behavior) at runtime.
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

class ArbiterNode : public rclcpp::Node {
 public:
  ArbiterNode()
      : rclcpp::Node("arbiter"),
        arbiter_(mrm::ArbiterConfig{
            declare_parameter<double>("max_decel", 3.0),
            declare_parameter<double>("max_jerk", 5.0),
            declare_parameter<double>("comms_continue_sec", 2.0)}) {
    const double hz = declare_parameter<double>("control_hz", 20.0);
    dt_ = 1.0 / hz;
    pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd", 10);
    sub_mode_ = create_subscription<mrm_msgs::msg::AdsMode>(
        "/ads_mode", 10, [this](mrm_msgs::msg::AdsMode::SharedPtr m) {
          auto new_mode = static_cast<mrm::AdsMode>(m->mode);
          if (new_mode == mrm::AdsMode::MRM && mode_ != mrm::AdsMode::MRM) {
            mrm_enter_ = now().seconds();
          }
          mode_ = new_mode;
          fault_ = static_cast<mrm::FaultClass>(m->fault_class);
        });
    sub_nom_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_nominal", 10, [this](geometry_msgs::msg::Twist::SharedPtr t) {
          nominal_ = mrm::Cmd{t->linear.x, t->angular.z};
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this]() { tick(); });
  }
 private:
  void tick() {
    const double t_in_mrm = (mode_ == mrm::AdsMode::MRM) ? now().seconds() - mrm_enter_ : 0.0;
    mrm::Cmd out = arbiter_.step(mode_, fault_, nominal_, speed_, dt_, t_in_mrm);
    speed_ = out.v;
    geometry_msgs::msg::Twist msg;
    msg.linear.x = out.v; msg.angular.z = out.w;
    pub_->publish(msg);
  }
  mrm::Arbiter arbiter_;
  mrm::AdsMode mode_ = mrm::AdsMode::NOMINAL;
  mrm::FaultClass fault_ = mrm::FaultClass::NONE;
  mrm::Cmd nominal_{0.0, 0.0};
  double speed_ = 0.0, dt_ = 0.05, mrm_enter_ = 0.0;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<mrm_msgs::msg::AdsMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_nom_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArbiterNode>());
  rclcpp::shutdown();
  return 0;
}
