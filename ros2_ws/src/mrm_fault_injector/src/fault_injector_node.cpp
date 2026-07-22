#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mrm_msgs/msg/heartbeat.hpp>
#include <mrm_msgs/msg/inject_cmd.hpp>
#include <set>
#include <string>

class FaultInjectorNode : public rclcpp::Node {
 public:
  FaultInjectorNode() : rclcpp::Node("fault_injector") {
    pub_lidar_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lidar", 10);
    pub_comms_ = create_publisher<mrm_msgs::msg::Heartbeat>("/comms_heartbeat", 10);
    sub_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/carla/lidar", 10, [this](sensor_msgs::msg::PointCloud2::SharedPtr m) {
          if (!dropped_.count("lidar")) pub_lidar_->publish(*m);
        });
    sub_comms_ = create_subscription<mrm_msgs::msg::Heartbeat>(
        "/carla/comms_heartbeat", 10, [this](mrm_msgs::msg::Heartbeat::SharedPtr m) {
          if (!dropped_.count("comms")) pub_comms_->publish(*m);
        });
    sub_inject_ = create_subscription<mrm_msgs::msg::InjectCmd>(
        "/inject", 10, [this](mrm_msgs::msg::InjectCmd::SharedPtr c) {
          if (c->action == mrm_msgs::msg::InjectCmd::DROP) dropped_.insert(c->target);
          else if (c->action == mrm_msgs::msg::InjectCmd::NONE) dropped_.erase(c->target);
        });
  }
 private:
  std::set<std::string> dropped_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lidar_;
  rclcpp::Publisher<mrm_msgs::msg::Heartbeat>::SharedPtr pub_comms_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
  rclcpp::Subscription<mrm_msgs::msg::Heartbeat>::SharedPtr sub_comms_;
  rclcpp::Subscription<mrm_msgs::msg::InjectCmd>::SharedPtr sub_inject_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
