#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mrm_msgs/msg/heartbeat.hpp>
#include <geometry_msgs/msg/twist.hpp>

using namespace std::chrono_literals;

// Stand-in for CARLA + the (not-yet-built, M2/M3) remote autopilot: publishes
// a steady LiDAR presence signal, comms heartbeat, and nominal cruise command
// so the safety pipeline (Tasks 1-6) can be exercised without CARLA.
class SyntheticSourceNode : public rclcpp::Node {
 public:
  SyntheticSourceNode() : rclcpp::Node("synthetic_source") {
    // publish_lidar / publish_cmd (default true): preserve M1/M2 behavior where
    // this node emits the synthetic /carla/lidar and /cmd_nominal streams. The
    // CARLA pipeline (M3) sets BOTH false so this node acts as a comms-ONLY stub
    // (publish_comms=true), leaving the real carla_bridge_node as the sole
    // source of /carla/lidar and /cmd_nominal -- mirrors how publish_comms
    // already gates its publisher+timer.
    const bool publish_lidar_enabled = declare_parameter<bool>("publish_lidar", true);
    if (publish_lidar_enabled) {
      pub_lidar_ = create_publisher<sensor_msgs::msg::PointCloud2>("/carla/lidar", 10);
      timer_lidar_ = create_wall_timer(100ms, [this]() { publish_lidar(); });  // 10 Hz
    }

    const bool publish_cmd_enabled = declare_parameter<bool>("publish_cmd", true);
    if (publish_cmd_enabled) {
      pub_cmd_nominal_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_nominal", 10);
      timer_cmd_ = create_wall_timer(50ms, [this]() { publish_cmd(); });       // 20 Hz
    }

    // publish_comms (default true): preserves M1 behavior where this node is
    // the sole synthetic comms source. The M2 remote-ops pipeline sets this
    // false so the real mrm_comms_bridge is structurally the only possible
    // /comms_heartbeat source, by construction -- no fault-injection DROP
    // race against process startup/teardown ordering required.
    const bool publish_comms_enabled = declare_parameter<bool>("publish_comms", true);
    if (publish_comms_enabled) {
      pub_comms_ = create_publisher<mrm_msgs::msg::Heartbeat>("/carla/comms_heartbeat", 10);
      timer_comms_ = create_wall_timer(200ms, [this]() { publish_comms(); });  // 5 Hz
    }
  }

 private:
  void publish_lidar() {
    sensor_msgs::msg::PointCloud2 m;
    m.header.stamp = now();
    m.header.frame_id = "lidar";
    pub_lidar_->publish(m);
  }
  void publish_comms() {
    mrm_msgs::msg::Heartbeat m;
    m.header.stamp = now();
    m.seq = comms_seq_++;
    pub_comms_->publish(m);
  }
  void publish_cmd() {
    geometry_msgs::msg::Twist m;
    m.linear.x = 8.0;
    pub_cmd_nominal_->publish(m);
  }
  uint32_t comms_seq_ = 0;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lidar_;
  rclcpp::Publisher<mrm_msgs::msg::Heartbeat>::SharedPtr pub_comms_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_nominal_;
  rclcpp::TimerBase::SharedPtr timer_lidar_, timer_comms_, timer_cmd_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SyntheticSourceNode>());
  rclcpp::shutdown();
  return 0;
}
