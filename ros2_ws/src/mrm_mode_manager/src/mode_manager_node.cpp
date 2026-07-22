#include <rclcpp/rclcpp.hpp>
#include <mrm_msgs/msg/health.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "mrm_mode_manager/mode_manager_fsm.hpp"
#include <cmath>
#include <map>
#include <string>

class ModeManagerNode : public rclcpp::Node {
 public:
  ModeManagerNode() : rclcpp::Node("mode_manager") {
    stop_speed_eps_ = declare_parameter<double>("stop_speed_eps", 0.05);
    pub_ = create_publisher<mrm_msgs::msg::AdsMode>("/ads_mode", 10);
    sub_health_ = create_subscription<mrm_msgs::msg::Health>(
        "/health", 20, [this](mrm_msgs::msg::Health::SharedPtr m) { on_health(*m); });
    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd", 10, [this](geometry_msgs::msg::Twist::SharedPtr c) {
          last_speed_ = c->linear.x;
          cmd_received_ = true;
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
    const bool stopped = cmd_received_ && std::abs(last_speed_) < stop_speed_eps_;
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
  bool cmd_received_ = false;
  rclcpp::Publisher<mrm_msgs::msg::AdsMode>::SharedPtr pub_;
  rclcpp::Subscription<mrm_msgs::msg::Health>::SharedPtr sub_health_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ModeManagerNode>());
  rclcpp::shutdown();
  return 0;
}
