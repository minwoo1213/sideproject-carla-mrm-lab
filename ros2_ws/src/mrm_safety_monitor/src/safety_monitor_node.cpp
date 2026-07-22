#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mrm_msgs/msg/health.hpp>
#include <mrm_msgs/msg/heartbeat.hpp>
#include "mrm_safety_monitor/health_evaluator.hpp"

using namespace std::chrono_literals;

class SafetyMonitorNode : public rclcpp::Node {
 public:
  SafetyMonitorNode() : rclcpp::Node("safety_monitor") {
    const double tick_hz = declare_parameter<double>("tick_hz", 20.0);
    lidar_eval_ = std::make_unique<mrm::HealthEvaluator>(mrm::MonitorConfig{
        declare_parameter<double>("lidar.timeout_sec", 0.2),
        declare_parameter<int>("lidar.consecutive_miss_threshold", 3)});
    comms_eval_ = std::make_unique<mrm::HealthEvaluator>(mrm::MonitorConfig{
        declare_parameter<double>("comms.timeout_sec", 0.5),
        declare_parameter<int>("comms.consecutive_miss_threshold", 3)});
    last_lidar_ = last_comms_ = now().seconds();
    pub_ = create_publisher<mrm_msgs::msg::Health>("/health", 10);
    sub_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar", 10, [this](sensor_msgs::msg::PointCloud2::SharedPtr) {
          last_lidar_ = now().seconds();
        });
    sub_comms_ = create_subscription<mrm_msgs::msg::Heartbeat>(
        "/comms_heartbeat", 10, [this](mrm_msgs::msg::Heartbeat::SharedPtr) {
          last_comms_ = now().seconds();
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / tick_hz),
                               [this]() { tick(); });
  }
 private:
  void publish(const std::string& source, mrm::HealthStatus s, double age) {
    mrm_msgs::msg::Health m;
    m.header.stamp = now();
    m.source = source;
    m.status = (s == mrm::HealthStatus::OK) ? m.OK
             : (s == mrm::HealthStatus::SUSPECT) ? m.SUSPECT : m.LOST;
    m.age_sec = static_cast<float>(age);
    pub_->publish(m);
  }
  void tick() {
    const double t = now().seconds();
    publish("lidar", lidar_eval_->update(t, last_lidar_), t - last_lidar_);
    publish("comms", comms_eval_->update(t, last_comms_), t - last_comms_);
  }
  std::unique_ptr<mrm::HealthEvaluator> lidar_eval_, comms_eval_;
  double last_lidar_{}, last_comms_{};
  rclcpp::Publisher<mrm_msgs::msg::Health>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
  rclcpp::Subscription<mrm_msgs::msg::Heartbeat>::SharedPtr sub_comms_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
