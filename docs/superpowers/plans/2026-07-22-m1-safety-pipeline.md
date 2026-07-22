# M1 — Layer 1 Safety Pipeline Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the CARLA-independent ROS2 safety pipeline (Fault Injector → Safety Monitor → ADS Mode Manager FSM → Fallback Arbiter → Evaluator) so that, driven by synthetic topics, it detects a lost input, transitions `NOMINAL → DEGRADED → MRM → MRC`, and produces a per-episode report — all under fast unit + integration tests, with no CARLA and no Go.

**Architecture:** Each safety component is split into a **pure decision class** (no ROS, unit-tested in isolation) plus a **thin rclcpp node wrapper** (subscriptions/timers/publishers only). This keeps tests fast (<100 ms, no ROS spin) and the algorithmic judgment reviewable. A launch file wires the nodes; synthetic publishers stand in for CARLA and the Go agent.

**Tech Stack:** ROS2 **Humble**, C++17 (rclcpp, ament_cmake, GoogleTest via `ament_add_gtest`), Python 3.10 (rclpy, pytest, numpy) for the Evaluator, YAML for all tunables, `colcon` build/test.

## Global Constraints

- **ROS2 distro: portable across Humble and Jazzy.** M1 is CARLA-free, so it is developed and tested on the workstation's **native Jazzy** (Humble is broken on this Ubuntu 24.04 host; Jazzy verified working 2026-07-22). Code MUST stay within the Humble∩Jazzy common rclcpp/rclpy API so it ports unchanged — Humble is required only at CARLA integration (M2/M3), which uses the `osrf/ros:humble-desktop` Docker container. Do NOT use Jazzy-only APIs.
- **C++ standard: C++17.** Warnings-as-errors off for MVP, but code must compile clean under `-Wall -Wextra`.
- **No magic numbers.** Every threshold (timeout, debounce N, max decel, max jerk, comms-continue duration, safe-stop point) is loaded from YAML in `config/`. Test code may hardcode values; node code may not.
- **Pure logic ≠ ROS plumbing.** Decision classes (`HealthEvaluator`, `ModeManagerFsm`, `Arbiter`) contain zero ROS includes and are unit-tested without spinning a node.
- **MRM-commit rule.** Once the FSM enters `MRM`, it must NOT revert to `NOMINAL`/`DEGRADED` even if the input recovers; it proceeds to `MRC`. Recovery to `NOMINAL` is allowed only from `DEGRADED`.
- **Naming:** files `snake_case`, classes `PascalCase`, constants `UPPER_SNAKE_CASE`, all identifiers English.
- **Commit after every green test.** Small, frequent commits.
- **Two state machines (scope note):** this plan builds ONLY the onboard safety FSM (Mode Manager). The Remote Ops Agent's *connection* FSM is Layer 3 (M2), out of scope here — comms liveness arrives as a plain `/comms_heartbeat` topic fed by a stub.

---

## Prerequisites (M0-lite: ROS2 build environment)

> Runbook, not TDD. Do it once before Task 1.

**Decision (2026-07-22, verified):** M1 is CARLA-free and distro-portable, so it is built and tested on the workstation's **native ROS2 Jazzy** (`/opt/ros/jazzy`), verified working (rclpy, rclcpp, sensor_msgs, ament_cmake_gtest/pytest, numpy all import/build). Native Humble is broken on this Ubuntu 24.04 host (python 3.12 ABI mismatch); the `osrf/ros:humble-desktop` Docker container is deferred to M2/M3 (CARLA integration), where the Humble-compatible DDS is actually required.

- [ ] Open a clean Jazzy shell for all build/test commands:
  ```bash
  source /opt/ros/jazzy/setup.bash
  cd ~/projects/carla-mrm-lab/ros2_ws
  ```
  (Do NOT source Humble in the same shell — mixing the two pollutes PYTHONPATH and breaks rclpy.)
- [ ] Verify once: `ros2 doctor --report >/dev/null 2>&1; python3 -c "import rclpy, numpy" && echo OK`.
- [ ] The plan's task commands say `/ws/ros2_ws` (the container mount path); on native Jazzy substitute the real path `~/projects/carla-mrm-lab/ros2_ws`. After the first build, also `source install/setup.bash`.

---

## File Structure

```
carla-mrm-lab/
├── ros2_ws/src/
│   ├── mrm_msgs/                         # interface package (C++/IDL)
│   │   ├── msg/{Health,AdsMode,InjectCmd,Heartbeat}.msg
│   │   ├── CMakeLists.txt  package.xml
│   ├── mrm_safety_monitor/
│   │   ├── include/mrm_safety_monitor/health_evaluator.hpp   # PURE
│   │   ├── src/health_evaluator.cpp                          # PURE
│   │   ├── src/safety_monitor_node.cpp                       # node wrapper
│   │   ├── test/test_health_evaluator.cpp
│   │   ├── CMakeLists.txt  package.xml
│   ├── mrm_mode_manager/
│   │   ├── include/mrm_mode_manager/mode_manager_fsm.hpp     # PURE
│   │   ├── src/mode_manager_fsm.cpp                          # PURE
│   │   ├── src/mode_manager_node.cpp                         # node wrapper
│   │   ├── test/test_mode_manager_fsm.cpp
│   │   ├── CMakeLists.txt  package.xml
│   ├── mrm_arbiter/
│   │   ├── include/mrm_arbiter/arbiter.hpp                   # PURE
│   │   ├── src/arbiter.cpp                                   # PURE
│   │   ├── src/arbiter_node.cpp                              # node wrapper
│   │   ├── test/test_arbiter.cpp
│   │   ├── CMakeLists.txt  package.xml
│   ├── mrm_fault_injector/
│   │   ├── src/fault_injector_node.cpp
│   │   ├── CMakeLists.txt  package.xml
│   ├── mrm_evaluator/                    # Python (ament_python)
│   │   ├── mrm_evaluator/metrics.py      # PURE metric functions
│   │   ├── mrm_evaluator/evaluator_node.py
│   │   ├── test/test_metrics.py
│   │   ├── setup.py  package.xml
│   └── mrm_bringup/
│       ├── launch/pipeline_synthetic.launch.py
│       ├── src/synthetic_source_node.cpp  # publishes /carla/lidar, /comms_heartbeat, nominal /cmd_nominal
│       ├── test/test_pipeline_e2e.py
│       ├── CMakeLists.txt  package.xml
├── config/
│   ├── monitor.yaml     scenarios.yaml     arbiter.yaml
```

**Topic contract (fixed for all tasks):**

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/carla/lidar` | `sensor_msgs/PointCloud2` | synthetic source (M1) / CARLA (M3) | Fault Injector |
| `/carla/comms_heartbeat` | `mrm_msgs/Heartbeat` | synthetic source (M1) / stub | Fault Injector |
| `/lidar` | `sensor_msgs/PointCloud2` | Fault Injector | Safety Monitor |
| `/comms_heartbeat` | `mrm_msgs/Heartbeat` | Fault Injector | Safety Monitor |
| `/inject` | `mrm_msgs/InjectCmd` | test / scenario | Fault Injector |
| `/health` | `mrm_msgs/Health` (one per source, latched-ish) | Safety Monitor | Mode Manager |
| `/ads_mode` | `mrm_msgs/AdsMode` | Mode Manager | Arbiter, Evaluator |
| `/cmd_nominal` | `geometry_msgs/Twist` | synthetic source / autopilot (M3) | Arbiter |
| `/cmd` | `geometry_msgs/Twist` | Arbiter | vehicle (M3) / Evaluator |

Longitudinal control convention: `Twist.linear.x` = target speed [m/s], `Twist.angular.z` = yaw rate [rad/s] (steer proxy).

---

### Task 1: Interface package `mrm_msgs`

**Files:**
- Create: `ros2_ws/src/mrm_msgs/msg/Health.msg`, `AdsMode.msg`, `InjectCmd.msg`, `Heartbeat.msg`
- Create: `ros2_ws/src/mrm_msgs/CMakeLists.txt`, `package.xml`

**Interfaces:**
- Produces: the four message types every other package consumes. Constants below are referenced by name in later tasks.

- [ ] **Step 1: Write the message definitions**

`Health.msg`:
```
std_msgs/Header header
string source        # "lidar" | "comms"
uint8 OK=0
uint8 SUSPECT=1
uint8 LOST=2
uint8 status
float32 age_sec      # seconds since last valid sample
```

`AdsMode.msg`:
```
std_msgs/Header header
uint8 NOMINAL=0
uint8 DEGRADED=1
uint8 MRM=2
uint8 MRC=3
uint8 RECOVERY=4
uint8 mode
uint8 FC_NONE=0
uint8 FC_SENSOR=1
uint8 FC_COMMS=2
uint8 fault_class
string reason
```

`InjectCmd.msg`:
```
std_msgs/Header header
string target        # "lidar" | "comms"
uint8 NONE=0
uint8 DROP=1
uint8 DELAY=2
uint8 CORRUPT=3
uint8 action
float32 duration_sec # 0 = until cleared
float32 param        # DELAY: seconds; CORRUPT: noise magnitude
```

`Heartbeat.msg`:
```
std_msgs/Header header
uint32 seq
```

- [ ] **Step 2: Write `package.xml`**

```xml
<?xml version="1.0"?>
<package format="3">
  <name>mrm_msgs</name>
  <version>0.1.0</version>
  <description>Interfaces for the MRM safety pipeline</description>
  <maintainer email="mwcha@movensys.com">Minwoo Cha</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>std_msgs</depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
</package>
```

- [ ] **Step 3: Write `CMakeLists.txt`**

```cmake
cmake_minimum_required(VERSION 3.8)
project(mrm_msgs)
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Health.msg"
  "msg/AdsMode.msg"
  "msg/InjectCmd.msg"
  "msg/Heartbeat.msg"
  DEPENDENCIES std_msgs
)
ament_package()
```

- [ ] **Step 4: Build and verify the interfaces generate**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_msgs && source install/setup.bash && ros2 interface show mrm_msgs/msg/AdsMode`
Expected: prints the `AdsMode` definition with the constants.

- [ ] **Step 5: Commit**

```bash
git add ros2_ws/src/mrm_msgs
git commit -m "feat(msgs): add mrm_msgs interface package (Health, AdsMode, InjectCmd, Heartbeat)"
```

---

### Task 2: Safety Monitor (`HealthEvaluator` pure class + node)

**Files:**
- Create: `ros2_ws/src/mrm_safety_monitor/include/mrm_safety_monitor/health_evaluator.hpp`
- Create: `ros2_ws/src/mrm_safety_monitor/src/health_evaluator.cpp`
- Create: `ros2_ws/src/mrm_safety_monitor/test/test_health_evaluator.cpp`
- Create: `ros2_ws/src/mrm_safety_monitor/src/safety_monitor_node.cpp`
- Create: `ros2_ws/src/mrm_safety_monitor/{CMakeLists.txt,package.xml}`
- Create: `config/monitor.yaml`

**Interfaces:**
- Consumes: nothing from other packages (pure logic).
- Produces: `HealthEvaluator` with `HealthStatus update(double now_sec, double last_seen_sec)` and `int miss_count() const`; enum `HealthStatus { OK, SUSPECT, LOST }`. The node publishes `mrm_msgs/Health` on `/health`, one message per configured source, at a fixed tick rate.

- [ ] **Step 1: Write the failing test**

`test/test_health_evaluator.cpp`:
```cpp
#include <gtest/gtest.h>
#include "mrm_safety_monitor/health_evaluator.hpp"

using mrm::HealthEvaluator;
using mrm::HealthStatus;
using mrm::MonitorConfig;

MonitorConfig cfg() { return MonitorConfig{/*timeout_sec=*/0.2, /*consecutive_miss_threshold=*/3}; }

TEST(HealthEvaluator, FreshSampleIsOk) {
  HealthEvaluator e(cfg());
  EXPECT_EQ(e.update(/*now=*/1.0, /*last_seen=*/0.95), HealthStatus::OK);
}

TEST(HealthEvaluator, FirstStaleTickIsSuspectNotLost) {
  HealthEvaluator e(cfg());
  EXPECT_EQ(e.update(1.0, 0.5), HealthStatus::SUSPECT);  // age 0.5 > 0.2, miss=1 < 3
}

TEST(HealthEvaluator, LostAfterNConsecutiveStaleTicks) {
  HealthEvaluator e(cfg());
  e.update(1.0, 0.5);  // miss 1 -> SUSPECT
  e.update(1.1, 0.5);  // miss 2 -> SUSPECT
  EXPECT_EQ(e.update(1.2, 0.5), HealthStatus::LOST);  // miss 3 -> LOST
}

TEST(HealthEvaluator, RecoveryResetsMissCount) {
  HealthEvaluator e(cfg());
  e.update(1.0, 0.5);           // SUSPECT (miss 1)
  EXPECT_EQ(e.update(1.1, 1.09), HealthStatus::OK);  // fresh -> reset
  EXPECT_EQ(e.miss_count(), 0);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_safety_monitor` 
Expected: FAIL — `health_evaluator.hpp` not found.

- [ ] **Step 3: Write the pure header + implementation**

`include/mrm_safety_monitor/health_evaluator.hpp`:
```cpp
#pragma once
namespace mrm {
enum class HealthStatus { OK, SUSPECT, LOST };
struct MonitorConfig {
  double timeout_sec;              // sample older than this = stale
  int consecutive_miss_threshold;  // this many stale ticks in a row = LOST
};
class HealthEvaluator {
 public:
  explicit HealthEvaluator(MonitorConfig cfg) : cfg_(cfg) {}
  HealthStatus update(double now_sec, double last_seen_sec);
  int miss_count() const { return miss_count_; }
 private:
  MonitorConfig cfg_;
  int miss_count_ = 0;
};
}  // namespace mrm
```

`src/health_evaluator.cpp`:
```cpp
#include "mrm_safety_monitor/health_evaluator.hpp"
namespace mrm {
HealthStatus HealthEvaluator::update(double now_sec, double last_seen_sec) {
  const double age = now_sec - last_seen_sec;
  if (age <= cfg_.timeout_sec) {
    miss_count_ = 0;
    return HealthStatus::OK;
  }
  ++miss_count_;
  if (miss_count_ >= cfg_.consecutive_miss_threshold) return HealthStatus::LOST;
  return HealthStatus::SUSPECT;
}
}  // namespace mrm
```

- [ ] **Step 4: Write `package.xml` and `CMakeLists.txt` (build lib + gtest)**

`package.xml`:
```xml
<?xml version="1.0"?>
<package format="3">
  <name>mrm_safety_monitor</name>
  <version>0.1.0</version>
  <description>Sensor/heartbeat health monitor</description>
  <maintainer email="mwcha@movensys.com">Minwoo Cha</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>
  <depend>std_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>mrm_msgs</depend>
  <test_depend>ament_cmake_gtest</test_depend>
</package>
```

`CMakeLists.txt`:
```cmake
cmake_minimum_required(VERSION 3.8)
project(mrm_safety_monitor)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mrm_msgs REQUIRED)

add_library(health_evaluator src/health_evaluator.cpp)
target_include_directories(health_evaluator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(health_evaluator PUBLIC cxx_std_17)

add_executable(safety_monitor_node src/safety_monitor_node.cpp)
target_link_libraries(safety_monitor_node health_evaluator)
ament_target_dependencies(safety_monitor_node rclcpp sensor_msgs mrm_msgs)

install(TARGETS safety_monitor_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_health_evaluator test/test_health_evaluator.cpp)
  target_link_libraries(test_health_evaluator health_evaluator)
endif()
ament_package()
```

- [ ] **Step 5: Run tests to verify they pass**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_safety_monitor && colcon test --packages-select mrm_safety_monitor && colcon test-result --verbose`
Expected: 4 tests PASS.

- [ ] **Step 6: Write the node wrapper + config**

`config/monitor.yaml`:
```yaml
safety_monitor:
  ros__parameters:
    tick_hz: 20.0
    sources: ["lidar", "comms"]
    lidar.timeout_sec: 0.2
    lidar.consecutive_miss_threshold: 3
    comms.timeout_sec: 0.5
    comms.consecutive_miss_threshold: 3
```

`src/safety_monitor_node.cpp`:
```cpp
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
```

- [ ] **Step 7: Rebuild and commit**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_safety_monitor`
Expected: build succeeds.
```bash
git add ros2_ws/src/mrm_safety_monitor config/monitor.yaml
git commit -m "feat(monitor): HealthEvaluator (timeout+debounce) + safety_monitor_node"
```

---

### Task 3: ADS Mode Manager (`ModeManagerFsm` pure class + node)

**Files:**
- Create: `ros2_ws/src/mrm_mode_manager/include/mrm_mode_manager/mode_manager_fsm.hpp`
- Create: `ros2_ws/src/mrm_mode_manager/src/mode_manager_fsm.cpp`
- Create: `ros2_ws/src/mrm_mode_manager/test/test_mode_manager_fsm.cpp`
- Create: `ros2_ws/src/mrm_mode_manager/src/mode_manager_node.cpp`
- Create: `ros2_ws/src/mrm_mode_manager/{CMakeLists.txt,package.xml}`

**Interfaces:**
- Consumes: `mrm::HealthStatus` (re-declared locally to avoid a link dependency — see note) via a small local enum; `/health` messages in the node.
- Produces: `ModeManagerFsm` with `void update(HealthStatus worst, FaultClass fc, bool vehicle_stopped)`, `AdsMode mode() const`, `FaultClass fault_class() const`; enums `AdsMode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY }`, `FaultClass { NONE, SENSOR, COMMS }`, `HealthStatus { OK, SUSPECT, LOST }`. Node publishes `mrm_msgs/AdsMode` on `/ads_mode`.

> Note: to keep pure classes dependency-free, `HealthStatus` is duplicated as a plain enum in `mode_manager_fsm.hpp`. The node maps `mrm_msgs/Health.status` → this enum.

- [ ] **Step 1: Write the failing test**

`test/test_mode_manager_fsm.cpp`:
```cpp
#include <gtest/gtest.h>
#include "mrm_mode_manager/mode_manager_fsm.hpp"
using namespace mrm;

TEST(ModeManagerFsm, SuspectGoesNominalToDegraded) {
  ModeManagerFsm f;
  f.update(HealthStatus::SUSPECT, FaultClass::SENSOR, false);
  EXPECT_EQ(f.mode(), AdsMode::DEGRADED);
  EXPECT_EQ(f.fault_class(), FaultClass::SENSOR);
}

TEST(ModeManagerFsm, DegradedRecoversToNominalOnOk) {
  ModeManagerFsm f;
  f.update(HealthStatus::SUSPECT, FaultClass::SENSOR, false);  // DEGRADED
  f.update(HealthStatus::OK, FaultClass::NONE, false);
  EXPECT_EQ(f.mode(), AdsMode::NOMINAL);
  EXPECT_EQ(f.fault_class(), FaultClass::NONE);
}

TEST(ModeManagerFsm, LostEntersMrm) {
  ModeManagerFsm f;
  f.update(HealthStatus::LOST, FaultClass::COMMS, false);
  EXPECT_EQ(f.mode(), AdsMode::MRM);
  EXPECT_EQ(f.fault_class(), FaultClass::COMMS);
}

TEST(ModeManagerFsm, MrmDoesNotRevertWhenInputRecovers) {  // MRM-commit rule
  ModeManagerFsm f;
  f.update(HealthStatus::LOST, FaultClass::SENSOR, false);  // MRM
  f.update(HealthStatus::OK, FaultClass::NONE, false);      // flap: input returns
  EXPECT_EQ(f.mode(), AdsMode::MRM);                        // still MRM
}

TEST(ModeManagerFsm, MrmReachesMrcWhenStopped) {
  ModeManagerFsm f;
  f.update(HealthStatus::LOST, FaultClass::SENSOR, false);  // MRM
  f.update(HealthStatus::LOST, FaultClass::SENSOR, true);   // vehicle stopped
  EXPECT_EQ(f.mode(), AdsMode::MRC);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_mode_manager`
Expected: FAIL — header not found.

- [ ] **Step 3: Write the pure header + implementation**

`include/mrm_mode_manager/mode_manager_fsm.hpp`:
```cpp
#pragma once
namespace mrm {
enum class HealthStatus { OK, SUSPECT, LOST };
enum class AdsMode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY };
enum class FaultClass { NONE, SENSOR, COMMS };
class ModeManagerFsm {
 public:
  void update(HealthStatus worst, FaultClass fc, bool vehicle_stopped);
  AdsMode mode() const { return mode_; }
  FaultClass fault_class() const { return fault_; }
 private:
  AdsMode mode_ = AdsMode::NOMINAL;
  FaultClass fault_ = FaultClass::NONE;
};
}  // namespace mrm
```

`src/mode_manager_fsm.cpp`:
```cpp
#include "mrm_mode_manager/mode_manager_fsm.hpp"
namespace mrm {
void ModeManagerFsm::update(HealthStatus worst, FaultClass fc, bool vehicle_stopped) {
  switch (mode_) {
    case AdsMode::NOMINAL:
      if (worst == HealthStatus::LOST) { mode_ = AdsMode::MRM; fault_ = fc; }
      else if (worst == HealthStatus::SUSPECT) { mode_ = AdsMode::DEGRADED; fault_ = fc; }
      break;
    case AdsMode::DEGRADED:
      if (worst == HealthStatus::LOST) { mode_ = AdsMode::MRM; fault_ = fc; }
      else if (worst == HealthStatus::OK) { mode_ = AdsMode::NOMINAL; fault_ = FaultClass::NONE; }
      break;
    case AdsMode::MRM:                       // COMMIT: no revert on recovery
      if (vehicle_stopped) mode_ = AdsMode::MRC;
      break;
    case AdsMode::MRC:
    case AdsMode::RECOVERY:
      break;                                 // terminal for MVP
  }
}
}  // namespace mrm
```

- [ ] **Step 4: Write `package.xml` + `CMakeLists.txt`**

`package.xml` mirrors Task 2's (name `mrm_mode_manager`, deps `rclcpp`, `mrm_msgs`, test_depend `ament_cmake_gtest`).

`CMakeLists.txt` (same shape as Task 2): build `mode_manager_fsm` lib, `mode_manager_node` executable linking it + `ament_target_dependencies(... rclcpp mrm_msgs)`, and `ament_add_gtest(test_mode_manager_fsm test/test_mode_manager_fsm.cpp)` linking the lib.

- [ ] **Step 5: Run tests to verify they pass**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_mode_manager && colcon test --packages-select mrm_mode_manager && colcon test-result --verbose`
Expected: 5 tests PASS.

- [ ] **Step 6: Write the node wrapper**

`src/mode_manager_node.cpp` — subscribes `/health`, keeps the latest status per source, maps worst status across sources (LOST > SUSPECT > OK) and picks the fault class of the worst source, reads `vehicle_stopped` from a subscribed `/cmd` (speed < eps) or a `/vehicle_stopped` bool for M1; on each `/health` (or a timer) calls `fsm_.update(...)` and publishes `/ads_mode`:
```cpp
#include <rclcpp/rclcpp.hpp>
#include <mrm_msgs/msg/health.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "mrm_mode_manager/mode_manager_fsm.hpp"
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
    const bool stopped = std::abs(last_speed_) < stop_speed_eps_;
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
```
> The `AdsMode` enum declaration order (`NOMINAL=0…RECOVERY=4`) and `FaultClass` (`NONE=0,SENSOR=1,COMMS=2`) deliberately match the `AdsMode.msg` constant values so the `static_cast` is correct. A follow-up test in Task 7 asserts the published mode timeline, catching any mismatch.

- [ ] **Step 7: Rebuild and commit**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_mode_manager`
```bash
git add ros2_ws/src/mrm_mode_manager
git commit -m "feat(mode-manager): ModeManagerFsm (NOMINAL/DEGRADED/MRM/MRC + MRM-commit) + node"
```

---

### Task 4: Fallback Arbiter (`Arbiter` pure class + node)

**Files:**
- Create: `ros2_ws/src/mrm_arbiter/include/mrm_arbiter/arbiter.hpp`
- Create: `ros2_ws/src/mrm_arbiter/src/arbiter.cpp`
- Create: `ros2_ws/src/mrm_arbiter/test/test_arbiter.cpp`
- Create: `ros2_ws/src/mrm_arbiter/src/arbiter_node.cpp`
- Create: `ros2_ws/src/mrm_arbiter/{CMakeLists.txt,package.xml}`
- Create: `config/arbiter.yaml`

**Interfaces:**
- Consumes: `AdsMode`, `FaultClass` (duplicated plain enums in `arbiter.hpp`, mapped from `/ads_mode` in the node).
- Produces: `Arbiter` with `Cmd step(AdsMode mode, FaultClass fc, Cmd nominal, double current_speed, double dt, double time_in_mrm_sec)`; struct `Cmd { double v; double w; }`; struct `ArbiterConfig { double max_decel; double max_jerk; double comms_continue_sec; }`. Node publishes `geometry_msgs/Twist` on `/cmd`.

- [ ] **Step 1: Write the failing test**

`test/test_arbiter.cpp`:
```cpp
#include <gtest/gtest.h>
#include "mrm_arbiter/arbiter.hpp"
using namespace mrm;

ArbiterConfig cfg() { return ArbiterConfig{/*max_decel=*/3.0, /*max_jerk=*/5.0, /*comms_continue_sec=*/2.0}; }

TEST(Arbiter, NominalPassesThrough) {
  Arbiter a(cfg());
  Cmd out = a.step(AdsMode::NOMINAL, FaultClass::NONE, Cmd{8.0, 0.1}, 8.0, 0.05, 0.0);
  EXPECT_DOUBLE_EQ(out.v, 8.0);
  EXPECT_DOUBLE_EQ(out.w, 0.1);
}

TEST(Arbiter, SensorMrmDeceleratesTowardZero) {
  Arbiter a(cfg());
  Cmd out = a.step(AdsMode::MRM, FaultClass::SENSOR, Cmd{8.0, 0.0}, 8.0, 0.1, 0.1);
  EXPECT_LT(out.v, 8.0);       // slowing
  EXPECT_GE(out.v, 0.0);       // never negative
}

TEST(Arbiter, CommsMrmContinuesBeforeDeferredStop) {
  Arbiter a(cfg());
  // within comms_continue window -> keep nominal speed
  Cmd early = a.step(AdsMode::MRM, FaultClass::COMMS, Cmd{8.0, 0.0}, 8.0, 0.1, 1.0);
  EXPECT_DOUBLE_EQ(early.v, 8.0);
  // after the window -> begin decel
  Cmd late = a.step(AdsMode::MRM, FaultClass::COMMS, Cmd{8.0, 0.0}, 8.0, 0.1, 2.5);
  EXPECT_LT(late.v, 8.0);
}

TEST(Arbiter, MrcCommandsZero) {
  Arbiter a(cfg());
  Cmd out = a.step(AdsMode::MRC, FaultClass::SENSOR, Cmd{8.0, 0.0}, 0.0, 0.1, 3.0);
  EXPECT_DOUBLE_EQ(out.v, 0.0);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_arbiter`
Expected: FAIL — header not found.

- [ ] **Step 3: Write the pure header + implementation**

`include/mrm_arbiter/arbiter.hpp`:
```cpp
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
```

`src/arbiter.cpp`:
```cpp
#include "mrm_arbiter/arbiter.hpp"
#include <algorithm>
namespace mrm {
Cmd Arbiter::brake(Cmd nominal, double current_speed, double dt) {
  applied_decel_ = std::min(cfg_.max_decel, applied_decel_ + cfg_.max_jerk * dt);
  const double v = std::max(0.0, current_speed - applied_decel_ * dt);
  return Cmd{v, nominal.w};   // keep steering to hold the lane
}
Cmd Arbiter::step(AdsMode mode, FaultClass fc, Cmd nominal,
                  double current_speed, double dt, double time_in_mrm_sec) {
  switch (mode) {
    case AdsMode::NOMINAL:
    case AdsMode::DEGRADED:
      applied_decel_ = 0.0;
      return nominal;
    case AdsMode::MRM:
      if (fc == FaultClass::COMMS && time_in_mrm_sec < cfg_.comms_continue_sec) {
        return nominal;                       // deferred stop: keep driving in-lane
      }
      return brake(nominal, current_speed, dt);
    case AdsMode::MRC:
    case AdsMode::RECOVERY:
      return Cmd{0.0, 0.0};
  }
  return Cmd{0.0, 0.0};
}
}  // namespace mrm
```

- [ ] **Step 4: Write `package.xml` + `CMakeLists.txt` + `config/arbiter.yaml`**

`config/arbiter.yaml`:
```yaml
arbiter:
  ros__parameters:
    max_decel: 3.0
    max_jerk: 5.0
    comms_continue_sec: 2.0
    control_hz: 20.0
```
`package.xml`/`CMakeLists.txt` follow Task 2's pattern (name `mrm_arbiter`; deps `rclcpp`, `geometry_msgs`, `mrm_msgs`; build `arbiter` lib + `arbiter_node` + gtest `test_arbiter`).

- [ ] **Step 5: Run tests to verify they pass**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_arbiter && colcon test --packages-select mrm_arbiter && colcon test-result --verbose`
Expected: 4 tests PASS.

- [ ] **Step 6: Write the node wrapper**

`src/arbiter_node.cpp` — subscribes `/ads_mode` (store mode+fault, stamp when MRM entered to compute `time_in_mrm_sec`) and `/cmd_nominal` (store latest nominal Twist); on a `control_hz` timer, tracks `current_speed` (from last published `/cmd.linear.x`), calls `arbiter_.step(...)`, publishes `/cmd`:
```cpp
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mrm_msgs/msg/ads_mode.hpp>
#include "mrm_arbiter/arbiter.hpp"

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
```

- [ ] **Step 7: Rebuild and commit**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_arbiter`
```bash
git add ros2_ws/src/mrm_arbiter config/arbiter.yaml
git commit -m "feat(arbiter): jerk-limited fallback arbiter (sensor prompt-stop, comms deferred-stop) + node"
```

---

### Task 5: Fault Injector node

**Files:**
- Create: `ros2_ws/src/mrm_fault_injector/src/fault_injector_node.cpp`
- Create: `ros2_ws/src/mrm_fault_injector/{CMakeLists.txt,package.xml}`

**Interfaces:**
- Consumes: `/carla/lidar` (`sensor_msgs/PointCloud2`), `/carla/comms_heartbeat` (`mrm_msgs/Heartbeat`), `/inject` (`mrm_msgs/InjectCmd`).
- Produces: `/lidar`, `/comms_heartbeat` — pass-through unless an active `DROP` for that target is in effect (MVP implements DROP; DELAY/CORRUPT stubbed as future but the enum exists).

- [ ] **Step 1: Write the failing integration test (drop behavior)**

`ros2_ws/src/mrm_fault_injector/test/test_fault_injector.py` (rclpy, launched via `launch_testing` or a simple spin test):
```python
import time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from mrm_msgs.msg import InjectCmd

def test_drop_blocks_republish():
    rclpy.init()
    node = Node("t")
    got = []
    node.create_subscription(PointCloud2, "/lidar", lambda m: got.append(m), 10)
    raw = node.create_publisher(PointCloud2, "/carla/lidar", 10)
    inj = node.create_publisher(InjectCmd, "/inject", 10)
    # baseline: republished
    raw.publish(PointCloud2()); _spin(node, 0.3)
    assert len(got) >= 1
    # inject DROP on lidar
    c = InjectCmd(); c.target = "lidar"; c.action = InjectCmd.DROP; inj.publish(c)
    _spin(node, 0.2)
    before = len(got)
    raw.publish(PointCloud2()); _spin(node, 0.3)
    assert len(got) == before          # dropped, not republished
    node.destroy_node(); rclpy.shutdown()

def _spin(node, secs):
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_fault_injector && colcon test --packages-select mrm_fault_injector`
Expected: FAIL — node executable missing / test cannot find `fault_injector`.

- [ ] **Step 3: Write the node**

`src/fault_injector_node.cpp`:
```cpp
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
```
`CMakeLists.txt`/`package.xml` follow Task 2's pattern (deps `rclcpp`, `sensor_msgs`, `mrm_msgs`; install `fault_injector_node`; register the python test with `ament_add_pytest_test(test_fault_injector test/test_fault_injector.py)` and `find_package(ament_cmake_pytest REQUIRED)`).

- [ ] **Step 4: Run test to verify it passes**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_fault_injector && colcon test --packages-select mrm_fault_injector && colcon test-result --verbose`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add ros2_ws/src/mrm_fault_injector
git commit -m "feat(injector): fault injector node with topic DROP for lidar/comms"
```

---

### Task 6: Evaluator (Python `metrics` pure functions + node)

**Files:**
- Create: `ros2_ws/src/mrm_evaluator/mrm_evaluator/metrics.py`
- Create: `ros2_ws/src/mrm_evaluator/test/test_metrics.py`
- Create: `ros2_ws/src/mrm_evaluator/mrm_evaluator/evaluator_node.py`
- Create: `ros2_ws/src/mrm_evaluator/{setup.py,package.xml}`

**Interfaces:**
- Produces: pure functions `time_to_stop(times, speeds) -> float`, `peak_decel(times, speeds) -> float`, `peak_jerk(times, speeds) -> float`, `mrm_trip_verdict(mode_series, health_series) -> str` (`"justified"|"false_positive"|"no_trip"`). Node records a rosbag2 and writes `report.json`.

- [ ] **Step 1: Write the failing test**

`test/test_metrics.py`:
```python
import numpy as np
from mrm_evaluator.metrics import time_to_stop, peak_decel, peak_jerk, mrm_trip_verdict

def test_time_to_stop_finds_first_zero_speed():
    t = np.array([0.0, 0.5, 1.0, 1.5])
    v = np.array([8.0, 4.0, 0.0, 0.0])
    assert time_to_stop(t, v) == 1.0

def test_peak_decel_is_max_negative_slope_magnitude():
    t = np.array([0.0, 1.0, 2.0])
    v = np.array([10.0, 7.0, 7.0])          # 3 m/s^2 then 0
    assert abs(peak_decel(t, v) - 3.0) < 1e-6

def test_peak_jerk_nonnegative():
    t = np.array([0.0, 0.1, 0.2, 0.3])
    v = np.array([8.0, 8.0, 6.0, 6.0])
    assert peak_jerk(t, v) >= 0.0

def test_verdict_justified_when_lost_precedes_mrm():
    modes = ["NOMINAL", "MRM", "MRC"]
    health = ["OK", "LOST", "LOST"]
    assert mrm_trip_verdict(modes, health) == "justified"

def test_verdict_false_positive_when_mrm_without_loss():
    modes = ["NOMINAL", "MRM"]
    health = ["OK", "OK"]
    assert mrm_trip_verdict(modes, health) == "false_positive"
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd /ws/ros2_ws/src/mrm_evaluator && python3 -m pytest test/test_metrics.py -q`
Expected: FAIL — `mrm_evaluator.metrics` not importable.

- [ ] **Step 3: Write the pure metrics module**

`mrm_evaluator/metrics.py`:
```python
"""Pure metric functions for MRM episode evaluation (no ROS)."""
from __future__ import annotations
import numpy as np


def time_to_stop(times: np.ndarray, speeds: np.ndarray) -> float:
    """Time of the first sample where speed reaches (approximately) zero."""
    stopped = np.flatnonzero(speeds <= 1e-3)
    return float(times[stopped[0]]) if stopped.size else float("nan")


def peak_decel(times: np.ndarray, speeds: np.ndarray) -> float:
    """Max deceleration magnitude [m/s^2] over the series (0 if never slowing)."""
    dv = np.diff(speeds)
    dt = np.diff(times)
    accel = np.divide(dv, dt, out=np.zeros_like(dv), where=dt > 0)
    decel = -accel
    return float(max(0.0, decel.max())) if decel.size else 0.0


def peak_jerk(times: np.ndarray, speeds: np.ndarray) -> float:
    """Max |jerk| [m/s^3] (magnitude of the change in acceleration)."""
    dt = np.diff(times)
    accel = np.divide(np.diff(speeds), dt, out=np.zeros_like(dt), where=dt > 0)
    if accel.size < 2:
        return 0.0
    dt2 = dt[1:]
    jerk = np.divide(np.diff(accel), dt2, out=np.zeros_like(dt2), where=dt2 > 0)
    return float(np.abs(jerk).max()) if jerk.size else 0.0


def mrm_trip_verdict(mode_series: list[str], health_series: list[str]) -> str:
    """Was entering MRM warranted? justified if a LOST occurred at/before MRM."""
    if "MRM" not in mode_series:
        return "no_trip"
    mrm_idx = mode_series.index("MRM")
    if any(h == "LOST" for h in health_series[: mrm_idx + 1]):
        return "justified"
    return "false_positive"
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cd /ws/ros2_ws/src/mrm_evaluator && python3 -m pytest test/test_metrics.py -q`
Expected: 5 PASS.

- [ ] **Step 5: Write the evaluator node + package files**

`mrm_evaluator/evaluator_node.py` — subscribes `/cmd` (speed), `/ads_mode`, `/health`; buffers `(t, speed)`, `(t, mode)`, `(t, health)`; starts a `ros2 bag record -o reports/<stamp> /cmd /ads_mode /health /lidar /comms_heartbeat` subprocess at start (or uses `rosbag2_py.Recorder`); on shutdown (or an `/episode_end` trigger) computes metrics via `metrics.py` and writes `reports/<stamp>/report.json` with `{time_to_stop, peak_decel, peak_jerk, verdict}`. `setup.py` registers console_script `evaluator_node = mrm_evaluator.evaluator_node:main`; `package.xml` is `ament_python` with `<exec_depend>rclpy</exec_depend>`, `<exec_depend>mrm_msgs</exec_depend>`, `<test_depend>ament_cmake_pytest</test_depend>`.

- [ ] **Step 6: Commit**

Run: `cd /ws/ros2_ws && colcon build --packages-select mrm_evaluator`
```bash
git add ros2_ws/src/mrm_evaluator
git commit -m "feat(evaluator): pure metric fns (ttl/decel/jerk/verdict) + recording node"
```

---

### Task 7: Synthetic pipeline + end-to-end integration test

**Files:**
- Create: `ros2_ws/src/mrm_bringup/src/synthetic_source_node.cpp`
- Create: `ros2_ws/src/mrm_bringup/launch/pipeline_synthetic.launch.py`
- Create: `ros2_ws/src/mrm_bringup/test/test_pipeline_e2e.py`
- Create: `ros2_ws/src/mrm_bringup/{CMakeLists.txt,package.xml}`
- Create: `config/scenarios.yaml`

**Interfaces:**
- Consumes: all nodes + topics from Tasks 1–6.
- Produces: `synthetic_source_node` that publishes `/carla/lidar` + `/carla/comms_heartbeat` at a steady rate and a steady `/cmd_nominal` (e.g. `linear.x=8.0`). The launch file starts injector→monitor→mode_manager→arbiter→evaluator with the YAML configs. The e2e test asserts the mode timeline.

- [ ] **Step 1: Write the failing e2e test (LiDAR-loss scenario)**

`test/test_pipeline_e2e.py`:
```python
import time, rclpy
from rclpy.node import Node
from mrm_msgs.msg import AdsMode, InjectCmd

def test_lidar_loss_drives_nominal_to_mrm():
    # Assumes `ros2 launch mrm_bringup pipeline_synthetic.launch.py` is already running.
    rclpy.init()
    node = Node("e2e")
    modes = []
    node.create_subscription(AdsMode, "/ads_mode",
                             lambda m: modes.append(m.mode), 10)
    inj = node.create_publisher(InjectCmd, "/inject", 10)

    _spin(node, 1.0)                       # settle: expect NOMINAL
    assert AdsMode.NOMINAL in modes

    c = InjectCmd(); c.target = "lidar"; c.action = InjectCmd.DROP
    inj.publish(c)
    _spin(node, 2.0)                       # after timeout+debounce -> MRM
    assert AdsMode.MRM in modes
    node.destroy_node(); rclpy.shutdown()

def _spin(node, secs):
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
```

- [ ] **Step 2: Write the synthetic source node**

`src/synthetic_source_node.cpp` — three timers: publish `sensor_msgs/PointCloud2` on `/carla/lidar` at 10 Hz, `mrm_msgs/Heartbeat` (incrementing seq) on `/carla/comms_heartbeat` at 5 Hz, and `geometry_msgs/Twist{linear.x=8.0}` on `/cmd_nominal` at 20 Hz. (Same rclcpp node/timer pattern as earlier tasks.)

- [ ] **Step 3: Write the launch file + `config/scenarios.yaml`**

`launch/pipeline_synthetic.launch.py` — a `launch.LaunchDescription` starting `synthetic_source_node`, `fault_injector_node`, `safety_monitor_node` (params `config/monitor.yaml`), `mode_manager_node`, `arbiter_node` (params `config/arbiter.yaml`), `evaluator_node`. `config/scenarios.yaml` documents scenario timings (e.g. lidar drop at t=... ) for scripted runs.

- [ ] **Step 4: Build, launch, and run the e2e test**

Run (terminal A): `cd /ws/ros2_ws && colcon build && source install/setup.bash && ros2 launch mrm_bringup pipeline_synthetic.launch.py`
Run (terminal B): `cd /ws/ros2_ws && source install/setup.bash && python3 -m pytest src/mrm_bringup/test/test_pipeline_e2e.py -q`
Expected: PASS — `NOMINAL` observed, then `MRM` after the LiDAR drop.

- [ ] **Step 5: Verify a report was produced**

Run: `ls reports/*/report.json && cat reports/*/report.json`
Expected: a JSON file with `verdict: "justified"` for the LiDAR-loss run.

- [ ] **Step 6: Commit**

```bash
git add ros2_ws/src/mrm_bringup config/scenarios.yaml
git commit -m "feat(bringup): synthetic source + launch + LiDAR-loss e2e test (NOMINAL->MRM->MRC)"
```

---

## Self-Review (completed against the spec)

- **Spec coverage:** Layer-1 components (Injector T5, Monitor T2, Mode Manager T3, Arbiter T4, Evaluator T6) ✅; FSM states + MRM-commit rule (T3) ✅; fault-class differentiation sensor/comms (T4) ✅; debounce (T2) ✅; rosbag2 `.db3` + `report.json` + MRM-trip verdict (T6) ✅; tests-without-CARLA (all tasks) ✅; YAML config / no magic numbers (T2/T4/T7) ✅. **Deferred to later plans (correctly out of M1 scope):** CARLA integration (M3), Go Remote Ops Agent + connection FSM (M2), full metrics plots + `docs/domain-bridge.md` + README (M4), comms deferred-stop *distance-based* safe-stop point (M1 uses a time-based window as the testable stand-in; distance-to-point refinement lands with CARLA in M3). These are noted, not gaps.
- **Placeholder scan:** DELAY/CORRUPT injector actions are intentionally enum-only for M1 (DROP is the tested path); flagged, not a silent TODO. No other placeholders.
- **Type consistency:** `AdsMode`/`FaultClass` plain-enum orders match `AdsMode.msg` constant values (used by `static_cast` in T3/T4 nodes; asserted by T7). `HealthStatus` duplicated intentionally in monitor and mode-manager pure headers (documented). `Cmd{v,w}` ↔ `Twist{linear.x, angular.z}` mapping consistent across T4 and T7.
