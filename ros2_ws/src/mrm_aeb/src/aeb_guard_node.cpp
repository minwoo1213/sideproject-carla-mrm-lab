#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mrm_msgs/msg/collision_risk.hpp>
#include "mrm_aeb/aeb_reflex.hpp"

// mrm::AebCfg / mrm::CollisionRisk (mrm_aeb/aeb_reflex.hpp, Task 2) index
// per-class thresholds by CollisionRisk::obstacle_class, a plain uint8_t that
// mirrors the wire CLASS_* constants below. Lock the assumed index layout
// (0=UNKNOWN 1=VEHICLE 2=VRU 3=STATIC, per aeb_reflex.hpp's own comment) to
// the actual message constants at compile time, same pattern as the
// enum<->message-constant static_asserts in mode_manager_node.cpp /
// arbiter_node.cpp / behavior_selector_node.cpp.
static_assert(mrm_msgs::msg::CollisionRisk::CLASS_UNKNOWN == 0,
              "CollisionRisk::CLASS_UNKNOWN must be index 0 to match mrm::AebCfg layout");
static_assert(mrm_msgs::msg::CollisionRisk::CLASS_VEHICLE == 1,
              "CollisionRisk::CLASS_VEHICLE must be index 1 to match mrm::AebCfg layout");
static_assert(mrm_msgs::msg::CollisionRisk::CLASS_VRU == 2,
              "CollisionRisk::CLASS_VRU must be index 2 to match mrm::AebCfg layout");
static_assert(mrm_msgs::msg::CollisionRisk::CLASS_STATIC == 3,
              "CollisionRisk::CLASS_STATIC must be index 3 to match mrm::AebCfg layout");

// Thin wrapper around mrm::aeb_override (the pure hard-brake reflex, Task 2):
// the FINAL gate on /cmd. It sits downstream of the arbiter's /cmd_planned
// and is the last thing standing between the planned command and the
// actuator. Per the design spec's AEB section it is an INDEPENDENT channel:
// it has its own detection source (/collision_risk, Task 7's obstacle
// sensor) and overrides on TTC/distance alone (per-class, direction-aware),
// regardless of which maneuver the behavior/arbiter layers are currently
// executing.
class AebGuardNode : public rclcpp::Node {
 public:
  AebGuardNode() : rclcpp::Node("aeb_guard") {
    using mrm_msgs::msg::CollisionRisk;
    cfg_.ttc_threshold[CollisionRisk::CLASS_UNKNOWN] =
        static_cast<float>(declare_parameter<double>("ttc_threshold_unknown", 2.5));
    cfg_.ttc_threshold[CollisionRisk::CLASS_VEHICLE] =
        static_cast<float>(declare_parameter<double>("ttc_threshold_vehicle", 1.5));
    cfg_.ttc_threshold[CollisionRisk::CLASS_VRU] =
        static_cast<float>(declare_parameter<double>("ttc_threshold_vru", 3.0));
    cfg_.ttc_threshold[CollisionRisk::CLASS_STATIC] =
        static_cast<float>(declare_parameter<double>("ttc_threshold_static", 1.5));
    cfg_.min_dist[CollisionRisk::CLASS_UNKNOWN] =
        static_cast<float>(declare_parameter<double>("min_dist_unknown", 6.0));
    cfg_.min_dist[CollisionRisk::CLASS_VEHICLE] =
        static_cast<float>(declare_parameter<double>("min_dist_vehicle", 3.0));
    cfg_.min_dist[CollisionRisk::CLASS_VRU] =
        static_cast<float>(declare_parameter<double>("min_dist_vru", 8.0));
    cfg_.min_dist[CollisionRisk::CLASS_STATIC] =
        static_cast<float>(declare_parameter<double>("min_dist_static", 3.0));
    // aeb.yaml also carries detection_range/hit_radius/only_dynamics under a
    // separate `mrm_carla_bridge:` key (Task 7's obstacle sensor), which this
    // node never declares or sees -- ROS 2 params-file loading only forwards
    // the top-level key matching a node's own name. That section is currently
    // documentation-only: no pipeline passes aeb.yaml to carla_bridge_node
    // (the bridge runs params-less), so the AUTHORITATIVE sensor values are the
    // bridge's declare_parameter defaults, which that key merely mirrors.

    pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd", 10);
    sub_risk_ = create_subscription<CollisionRisk>(
        "/collision_risk", 10, [this](CollisionRisk::SharedPtr m) {
          risk_.obstacle_present = m->obstacle_present;
          risk_.distance_m = m->distance_m;
          risk_.ttc_s = m->ttc_s;
          risk_.closing_speed_mps = m->closing_speed_mps;
          risk_.obstacle_class = m->obstacle_class;
        });
    sub_planned_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_planned", 10, [this](geometry_msgs::msg::Twist::SharedPtr t) { on_planned(*t); });
  }

 private:
  void on_planned(const geometry_msgs::msg::Twist& t) {
    // risk_ default-constructs to obstacle_present=false and is only ever
    // overwritten by an ACTUAL /collision_risk message, so an ABSENT channel
    // (never received) passes `planned` through unchanged for free. A
    // channel that stops arriving AFTER being seen once (stale) is NOT
    // separately guarded here -- /collision_risk's own liveness is explicitly
    // out of scope for this MVP (see Task 6 brief): the collision channel
    // going down must not brake spuriously, and adding an independent
    // timeout is future work for a dedicated liveness source (mirroring how
    // safety_monitor watches /lidar and /comms_heartbeat), not a check to
    // duplicate ad hoc in this thin gate.
    const mrm::Cmd planned{static_cast<float>(t.linear.x), static_cast<float>(t.angular.z)};
    const mrm::Cmd out = mrm::aeb_override(risk_, planned, cfg_);
    geometry_msgs::msg::Twist msg;
    msg.linear.x = out.v;
    msg.angular.z = out.w;
    pub_->publish(msg);
  }

  mrm::AebCfg cfg_{};
  mrm::CollisionRisk risk_{};  // obstacle_present=false until the first /collision_risk arrives
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<mrm_msgs::msg::CollisionRisk>::SharedPtr sub_risk_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_planned_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AebGuardNode>());
  rclcpp::shutdown();
  return 0;
}
