# MRM Behavior Layer — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Add a context/ODD-aware Minimal-Risk-Maneuver selection layer (a pure, standards-grounded decision policy) plus an independent AEB collision-braking channel, so the vehicle picks the appropriate maneuver from context (clear a junction, defer to a safe point, prompt-stop, emergency-stop, creep-to-shoulder) and never drives into a detected obstacle.

**Architecture:** 3-layer — `mode_manager` (when) → `behavior_selector` [pure `MrmBehaviorPolicy` + `odd.yaml`] (which maneuver) → `arbiter` (how: execute the maneuver profile, publishes `/cmd_planned`) → `aeb_guard` [pure `AebReflex`] (independent final gate: hard-brake on imminent collision) → `/cmd`. The `carla_bridge` publishes `/odd_context` (CARLA map geometry) and `/collision_risk` (a `sensor.other.obstacle` independent of the LiDAR).

**Tech Stack:** ROS2 Jazzy, C++17 (safety core, gtest), Python (evaluator), CARLA 0.9.16 client, `colcon build --merge-install`, launch_testing for e2e. Spec: `docs/superpowers/specs/2026-07-24-mrm-behavior-design.md`.

## Global Constraints

- **Build:** `colcon build --merge-install` ALWAYS (never isolated — breaks discovery). Clean shell: `env -i HOME="$HOME" PATH="/usr/local/bin:/usr/bin:/bin" bash -lc 'source /opt/ros/jazzy/setup.bash && cd ~/projects/carla-mrm-lab/ros2_ws && colcon build --merge-install && source install/setup.bash && <cmd>'`. Baseline before this milestone: **51 tests, 0 failures**; every task must keep the suite green.
- **carla client** is on the standard user-site (`~/.local/.../carla`); test `import carla` from a non-repo cwd (repo-root import is a cwd-shadow fake).
- **ament_python console_scripts** are NOT found by `ros2 run` under merge-install; launch files resolve them with the repo's `_resolve_executable()` helper. C++ (ament_cmake) nodes ARE found by `ros2 run`/launch. The CARLA bridge console_script is `carla_bridge_node`.
- **CARLA server:** `docker compose -f carla/docker-compose.yml up -d --wait`; teardown via SIGINT (never `kill -9` — wedges sync mode); restart if wedged. Blackwell recipe (Xvfb + `-norhithread` + NVIDIA Vulkan ICD) is in the compose.
- **Enum ↔ message constants** must be locked with `static_assert` at each node's translation point (see the existing `mode_manager_node.cpp` / `arbiter_node.cpp` pattern).
- **Pure classes** carry ZERO ROS/CARLA includes and are exhaustively gtest-tested; **nodes are thin** wrappers. No magic numbers — tunables in YAML.
- **Fail-safe direction:** no-context → PROMPT_STOP; commanded speed is monotonically non-increasing within MRM (never re-accelerate); AEB override always wins.
- English identifiers; informed-prototype framing (no compliance claims).

---

## File structure

```
config/odd.yaml                                   # NEW: behavior policy flags + tunables
config/aeb.yaml                                   # NEW: AEB thresholds + obstacle-sensor params
SAFETY_CASE.md                                    # EXTEND: decision matrix + AEB channel + standards
ros2_ws/src/
  mrm_msgs/msg/{OddContext,MrmManeuver,CollisionRisk}.msg   # NEW messages
  mrm_behavior/                                   # NEW C++ pkg
    include/mrm_behavior/behavior_policy.hpp       # pure: enums, BehaviorContext, select()
    src/behavior_policy.cpp                        # decision cascade
    src/behavior_selector_node.cpp                 # thin node
    test/test_behavior_policy.cpp                  # exhaustive gtest
  mrm_aeb/                                         # NEW C++ pkg
    include/mrm_aeb/aeb_reflex.hpp                  # pure: CollisionRisk, Cmd, override_cmd()
    src/aeb_guard_node.cpp                          # thin final-gate node
    test/test_aeb_reflex.cpp                        # gtest
  mrm_arbiter/                                     # MODIFY: maneuver execution + /cmd_planned + staleness
  mrm_carla_bridge/                               # MODIFY: /odd_context + obstacle sensor + lateral
  mrm_bringup/                                     # MODIFY: pipeline_behavior launch + e2e
  mrm_evaluator/                                  # MODIFY: behavior metrics + maneuver verdict
```

---

### Task 1: `mrm_msgs` — OddContext, MrmManeuver, CollisionRisk

**Files:**
- Create: `ros2_ws/src/mrm_msgs/msg/OddContext.msg`, `MrmManeuver.msg`, `CollisionRisk.msg`
- Modify: `ros2_ws/src/mrm_msgs/CMakeLists.txt` (add the three `msg/*.msg` to `rosidl_generate_interfaces`)

**Interfaces — Produces:** the three message types used by every later task.

- [ ] **Step 1: Write `OddContext.msg`**
```
std_msgs/Header header
bool in_junction
float32 dist_to_junction_m    # metres to next junction ahead; -1 = none in lookahead
uint8 LANE_DRIVING=0
uint8 LANE_SHOULDER=1
uint8 LANE_SIDEWALK=2
uint8 LANE_OTHER=3
uint8 lane_type
float32 speed_limit_mps
float32 dist_to_safe_stop_m   # metres to next safe-stop candidate; -1 = none
bool shoulder_available
float32 lane_width_m
float32 lane_offset_m
```

- [ ] **Step 2: Write `MrmManeuver.msg`**
```
std_msgs/Header header
uint8 NONE=0
uint8 PROMPT_STOP=1
uint8 DEFERRED_TO_SAFE_POINT=2
uint8 CLEAR_CONFLICT_ZONE=3
uint8 EMERGENCY_STOP=4
uint8 LIMP_TO_SAFE_EXIT=5
uint8 CREEP_TO_SHOULDER_EDGE=6
uint8 REDUCED_SPEED_CONTINUE=7
uint8 maneuver
```

- [ ] **Step 3: Write `CollisionRisk.msg`**
```
std_msgs/Header header
bool obstacle_present
float32 distance_m
float32 ttc_s
```

- [ ] **Step 4: Register in CMakeLists.txt** — add `"msg/OddContext.msg" "msg/MrmManeuver.msg" "msg/CollisionRisk.msg"` to the existing `rosidl_generate_interfaces(${PROJECT_NAME} ...)` call (keep `DEPENDENCIES std_msgs`).

- [ ] **Step 5: Build + verify introspection** (the `ros2 interface show` CLI is unreliable under `env -i` on Jazzy — use python):
Run: `colcon build --merge-install --packages-select mrm_msgs && source install/setup.bash && cd /tmp && python3 -c "from mrm_msgs.msg import OddContext, MrmManeuver, CollisionRisk; print(MrmManeuver.CLEAR_CONFLICT_ZONE, OddContext.LANE_SHOULDER)"`
Expected: prints `3 1`.

- [ ] **Step 6: Commit**
```bash
git add ros2_ws/src/mrm_msgs
git commit -m "feat(msgs): OddContext, MrmManeuver, CollisionRisk for the behavior layer"
```

---

### Task 2: `mrm_behavior` package + pure `MrmBehaviorPolicy` (decision cascade) — TDD

**Files:**
- Create: `mrm_behavior/include/mrm_behavior/behavior_policy.hpp`, `src/behavior_policy.cpp`, `test/test_behavior_policy.cpp`, `package.xml`, `CMakeLists.txt`
- (Package scaffolding mirrors `mrm_arbiter` — ament_cmake, gtest via `ament_add_gtest`.)

**Interfaces — Produces (the pure header, consumed by Tasks 4 & 5):**
```cpp
// behavior_policy.hpp — NO ROS/CARLA includes
namespace mrm {
enum class Mode { NOMINAL, DEGRADED, MRM, MRC, RECOVERY };   // mirror AdsMode msg constants
enum class FaultClass { NONE, SENSOR, COMMS };
enum class Maneuver { NONE, PROMPT_STOP, DEFERRED_TO_SAFE_POINT, CLEAR_CONFLICT_ZONE,
                      EMERGENCY_STOP, LIMP_TO_SAFE_EXIT, CREEP_TO_SHOULDER_EDGE,
                      REDUCED_SPEED_CONTINUE };   // values 0..7 mirror MrmManeuver
struct BehaviorContext {
  // geometric (from /odd_context)
  bool in_junction = false;
  float dist_to_junction_m = -1.0f;    // -1 = none
  float dist_to_safe_stop_m = -1.0f;   // -1 = none
  bool shoulder_available = false;
  // resolved policy (selector merges odd.yaml + odd_bounds)
  bool in_odd = true;
  bool comms_critical = false;
  bool prefer_shoulder = false;
  bool seek_safe_exit = false;
  bool sensor_redundancy = false;      // gates DEGRADED limp only
  bool context_valid = false;          // false => /odd_context stale/absent => fallback
};
struct BehaviorCfg { float junction_clear_margin_m = 8.0f; };

Maneuver select_maneuver(Mode mode, FaultClass fc,
                         const BehaviorContext& c, const BehaviorCfg& cfg);
}  // namespace mrm
```

- [ ] **Step 1: Scaffold the package** — copy `mrm_arbiter/package.xml` + `CMakeLists.txt` shape; name `mrm_behavior`; `<depend>mrm_msgs</depend>` (for the node in Task 5, not the pure class); register `behavior_policy.cpp` as a library and `test/test_behavior_policy.cpp` via `ament_add_gtest`.

- [ ] **Step 2: Write the failing exhaustive test** `test/test_behavior_policy.cpp` (gtest). Include at minimum:
```cpp
#include <gtest/gtest.h>
#include "mrm_behavior/behavior_policy.hpp"
using namespace mrm;
static BehaviorContext valid() { BehaviorContext c; c.context_valid = true; c.in_odd = true; return c; }
static const BehaviorCfg CFG{8.0f};

TEST(Policy, NominalNone)   { EXPECT_EQ(select_maneuver(Mode::NOMINAL, FaultClass::NONE, valid(), CFG), Maneuver::NONE); }
TEST(Policy, DegradedBaselineReducedSpeed) {
  auto c = valid(); c.seek_safe_exit = false;
  EXPECT_EQ(select_maneuver(Mode::DEGRADED, FaultClass::SENSOR, c, CFG), Maneuver::REDUCED_SPEED_CONTINUE); }
TEST(Policy, DegradedSeekExitLimps) {
  auto c = valid(); c.seek_safe_exit = true; c.dist_to_safe_stop_m = 30.0f;
  EXPECT_EQ(select_maneuver(Mode::DEGRADED, FaultClass::SENSOR, c, CFG), Maneuver::LIMP_TO_SAFE_EXIT); }
TEST(Policy, NoContextFallbackPromptStop) {
  BehaviorContext c; c.context_valid = false;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, JunctionOverridesCommsDeferred) {   // P1 beats P4
  auto c = valid(); c.in_junction = true; c.dist_to_safe_stop_m = 50.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::CLEAR_CONFLICT_ZONE); }
TEST(Policy, ApproachingJunctionWithinMarginClears) {
  auto c = valid(); c.dist_to_junction_m = 5.0f;   // < 8
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::CLEAR_CONFLICT_ZONE); }
TEST(Policy, JunctionBoundaryAtMarginDoesNotClear) {
  auto c = valid(); c.dist_to_junction_m = 8.0f;    // not < 8
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, OddExitEmergency) {
  auto c = valid(); c.in_odd = false;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::EMERGENCY_STOP); }
TEST(Policy, CommsCriticalPromptStop) {
  auto c = valid(); c.comms_critical = true; c.dist_to_safe_stop_m = 50.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, CommsDeferredToSafePoint) {
  auto c = valid(); c.dist_to_safe_stop_m = 50.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::DEFERRED_TO_SAFE_POINT); }
TEST(Policy, CommsDeferredPrefersShoulder) {
  auto c = valid(); c.dist_to_safe_stop_m = 50.0f; c.shoulder_available = true; c.prefer_shoulder = true;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::CREEP_TO_SHOULDER_EDGE); }
TEST(Policy, CommsNoSafePointPromptStop) {
  auto c = valid(); c.dist_to_safe_stop_m = -1.0f;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMMS, c, CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, SensorLossPromptStop) {
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, valid(), CFG), Maneuver::PROMPT_STOP); }
TEST(Policy, SensorLossPrefersShoulder) {
  auto c = valid(); c.shoulder_available = true; c.prefer_shoulder = true;
  EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::SENSOR, c, CFG), Maneuver::CREEP_TO_SHOULDER_EDGE); }
```

- [ ] **Step 3: Run test → FAIL** (link error / undefined `select_maneuver`).
Run: `colcon build --merge-install --packages-select mrm_behavior 2>&1 | tail -5` (expect compile/link error, or build the test and it fails to find the symbol).

- [ ] **Step 4: Implement `behavior_policy.cpp`** (the exact cascade from spec §3):
```cpp
#include "mrm_behavior/behavior_policy.hpp"
namespace mrm {
Maneuver select_maneuver(Mode mode, FaultClass fc,
                         const BehaviorContext& c, const BehaviorCfg& cfg) {
  if (mode == Mode::NOMINAL || mode == Mode::MRC || mode == Mode::RECOVERY)
    return Maneuver::NONE;                                  // arbiter handles nominal / full stop
  if (mode == Mode::DEGRADED) {
    if (c.seek_safe_exit && c.dist_to_safe_stop_m >= 0.0f) return Maneuver::LIMP_TO_SAFE_EXIT;
    return Maneuver::REDUCED_SPEED_CONTINUE;
  }
  // mode == MRM — priority cascade (first match wins)
  if (!c.context_valid) return Maneuver::PROMPT_STOP;                                   // no-context fallback
  if (c.in_junction ||
      (c.dist_to_junction_m >= 0.0f && c.dist_to_junction_m < cfg.junction_clear_margin_m))
    return Maneuver::CLEAR_CONFLICT_ZONE;                                               // P1 position hazard
  if (!c.in_odd) return Maneuver::EMERGENCY_STOP;                                       // P2 ODD exit
  if (fc == FaultClass::COMMS && c.comms_critical) return Maneuver::PROMPT_STOP;        // P3 escalate
  if (fc == FaultClass::COMMS && c.dist_to_safe_stop_m >= 0.0f)                         // P4 deferred
    return (c.shoulder_available && c.prefer_shoulder)
             ? Maneuver::CREEP_TO_SHOULDER_EDGE : Maneuver::DEFERRED_TO_SAFE_POINT;
  if (fc == FaultClass::COMMS) return Maneuver::PROMPT_STOP;                            // P5 no safe point
  if (fc == FaultClass::SENSOR)                                                        // P6 sensor
    return (c.shoulder_available && c.prefer_shoulder)
             ? Maneuver::CREEP_TO_SHOULDER_EDGE : Maneuver::PROMPT_STOP;
  return Maneuver::EMERGENCY_STOP;                                                      // P7 safety net
}
}  // namespace mrm
```

- [ ] **Step 5: Run test → PASS.** Run: `colcon build --merge-install --packages-select mrm_behavior && colcon test --merge-install --packages-select mrm_behavior && colcon test-result --verbose`. Expected: all policy tests pass, output pristine.

- [ ] **Step 6: Commit** `feat(behavior): pure MrmBehaviorPolicy decision cascade + exhaustive tests`.

---

### Task 3: `mrm_aeb` package + pure `AebReflex` — TDD

**Files:** Create `mrm_aeb/include/mrm_aeb/aeb_reflex.hpp`, `src/aeb_reflex.cpp`, `test/test_aeb_reflex.cpp`, `package.xml`, `CMakeLists.txt`.

**Interfaces — Produces (consumed by Task 6):**
```cpp
// aeb_reflex.hpp — NO ROS/CARLA includes
namespace mrm {
struct CollisionRisk { bool obstacle_present = false; float distance_m = 1e9f; float ttc_s = 1e9f; };
struct Cmd { float v = 0.0f; float w = 0.0f; };
struct AebCfg { float ttc_threshold = 1.5f; float min_dist = 3.0f; };
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg);
}
```

- [ ] **Step 1: Scaffold package** (mirror `mrm_behavior` from Task 2).

- [ ] **Step 2: Failing test** `test_aeb_reflex.cpp`:
```cpp
#include <gtest/gtest.h>
#include "mrm_aeb/aeb_reflex.hpp"
using namespace mrm;
static const AebCfg CFG{1.5f, 3.0f};
TEST(Aeb, NoObstaclePassThrough) {
  CollisionRisk r; Cmd out = aeb_override(r, Cmd{8.0f, 0.2f}, CFG);
  EXPECT_FLOAT_EQ(out.v, 8.0f); EXPECT_FLOAT_EQ(out.w, 0.2f); }
TEST(Aeb, ImminentTtcHardBrake) {
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 1.0f; r.distance_m = 20.0f;
  Cmd out = aeb_override(r, Cmd{8.0f, 0.2f}, CFG);
  EXPECT_FLOAT_EQ(out.v, 0.0f); EXPECT_FLOAT_EQ(out.w, 0.2f); }   // hold steer
TEST(Aeb, CloseDistanceHardBrake) {
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 9.0f; r.distance_m = 2.0f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{8.0f, 0.0f}, CFG).v, 0.0f); }
TEST(Aeb, TtcAtThresholdPassesThrough) {   // strict <, so ttc==thr is NOT imminent
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 1.5f; r.distance_m = 20.0f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{8.0f, 0.0f}, CFG).v, 8.0f); }
TEST(Aeb, ObstacleFlagRequired) {   // present=false ignores ttc
  CollisionRisk r; r.obstacle_present = false; r.ttc_s = 0.1f; r.distance_m = 0.5f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{8.0f, 0.0f}, CFG).v, 8.0f); }
TEST(Aeb, IndependenceOverridesAnyPlanned) {
  CollisionRisk r; r.obstacle_present = true; r.ttc_s = 0.5f;
  EXPECT_FLOAT_EQ(aeb_override(r, Cmd{99.0f, 5.0f}, CFG).v, 0.0f); }
```

- [ ] **Step 3: Run → FAIL.**

- [ ] **Step 4: Implement `aeb_reflex.cpp`:**
```cpp
#include "mrm_aeb/aeb_reflex.hpp"
namespace mrm {
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg) {
  if (r.obstacle_present && (r.ttc_s < cfg.ttc_threshold || r.distance_m < cfg.min_dist))
    return Cmd{0.0f, planned.w};   // hard brake, hold steer
  return planned;
}
}
```

- [ ] **Step 5: Run → PASS** (`colcon test --packages-select mrm_aeb`).

- [ ] **Step 6: Commit** `feat(aeb): pure AebReflex hard-brake override + tests`.

---

### Task 4: `mrm_arbiter` — maneuver execution, `/cmd_planned`, staleness guard

**Files:**
- Modify: `mrm_arbiter/include/mrm_arbiter/arbiter.hpp`, `src/arbiter.cpp`, `src/arbiter_node.cpp`, `test/…`, `CMakeLists.txt`/`package.xml` (add `<depend>mrm_msgs</depend>`, `<depend>mrm_behavior</depend>` for the `Maneuver` enum — or mirror the enum locally with `static_assert`).

**Interfaces — Consumes:** `mrm::Maneuver` (Task 2). **Produces:** a maneuver-driven `Arbiter::step`. The node subscribes `/mrm_maneuver` (`mrm_msgs/MrmManeuver`) + `/ads_mode` (for the mode context the staleness guard needs) + `/cmd_nominal` + `/carla/ego_speed`, publishes **`/cmd_planned`** (was `/cmd`).

New pure interface (replaces the old mode/fault step):
```cpp
struct ManeuverCfg {   // from arbiter.yaml
  double max_decel;         // PROMPT_STOP jerk-limited target
  double max_jerk;
  double emergency_decel;   // EMERGENCY_STOP (no jerk cap)
  double reduced_speed;     // DEFERRED/CLEAR/LIMP/REDUCED continue speed
  double clear_speed;       // CLEAR_CONFLICT_ZONE speed
  double creep_speed;       // CREEP_TO_SHOULDER_EDGE
  double creep_lateral_w;   // CREEP steering command (lateral nudge)
};
Cmd Arbiter::step(Maneuver m, Cmd nominal, double v_cur, double dt);
```

**Profile semantics** (longitudinal target + optional lateral; the **non-re-acceleration invariant** = commanded `v = min(profile_target, v_cur)` for every non-NONE maneuver so speed is monotone non-increasing; stops ramp via jerk-limited decel):
- `NONE` → `nominal` (reset `applied_decel_=0`).
- `REDUCED_SPEED_CONTINUE` / `DEFERRED_TO_SAFE_POINT` / `LIMP_TO_SAFE_EXIT` → `{min(reduced_speed, v_cur), nominal.w}`.
- `CLEAR_CONFLICT_ZONE` → `{min(clear_speed, v_cur), nominal.w}`.
- `CREEP_TO_SHOULDER_EDGE` → `{min(creep_speed, v_cur), creep_lateral_w}`.
- `PROMPT_STOP` → jerk-limited decel to 0 (reuse existing `brake()`).
- `EMERGENCY_STOP` → `{max(0, v_cur - emergency_decel*dt), nominal.w}` (no jerk cap).

- [ ] **Step 1: Failing tests** (extend `mrm_arbiter/test`): PROMPT_STOP ramps down (v < v_cur, jerk-limited); EMERGENCY_STOP decels faster than PROMPT_STOP for the same dt; REDUCED_SPEED_CONTINUE never exceeds v_cur (non-re-accel: v_cur=2, reduced=6 → out.v==2); CLEAR uses clear_speed clamped by v_cur; CREEP sets w==creep_lateral_w; NONE passes nominal through. Write concrete `EXPECT_*` for each.

- [ ] **Step 2: Run → FAIL** (new signature/symbols).

- [ ] **Step 3: Implement** the new `Arbiter::step(Maneuver, Cmd, v_cur, dt)` per the profile table above (keep the jerk-limited `brake()` helper; add the `min(target, v_cur)` non-re-accel clamp for continue maneuvers). Update `arbiter_node.cpp`: subscribe `/mrm_maneuver`, publish `/cmd_planned`, add a **staleness guard** — if no `/mrm_maneuver` received within `maneuver_timeout_sec` while mode≠NOMINAL, command `PROMPT_STOP` (fail-safe brake, not nominal). `static_assert` the `Maneuver` enum ↔ `MrmManeuver` constants.

- [ ] **Step 4: Run → PASS** + full suite stays green (`colcon test --merge-install`; the other packages must not regress).

- [ ] **Step 5: Commit** `feat(arbiter): execute per-maneuver profiles, publish /cmd_planned + staleness guard`.

---

### Task 5: `behavior_selector` node (thin) + `config/odd.yaml`

**Files:** Create `mrm_behavior/src/behavior_selector_node.cpp` (add `console`/executable to `CMakeLists.txt`), `config/odd.yaml`.

**Interfaces — Consumes:** `select_maneuver` (Task 2). Subscribes `/ads_mode` (`mrm_msgs/AdsMode`), `/odd_context` (`OddContext`), `/carla/ego_speed` (`Float32`). **Produces:** `/mrm_maneuver` (`MrmManeuver`) at the mode/context update rate.

**odd.yaml keys:** `comms_critical` (bool), `sensor_redundancy` (bool), `prefer_shoulder` (bool), `seek_safe_exit` (bool), `junction_clear_margin_m` (float), `odd_min_speed_mps`, `odd_max_speed_mps`, `odd_context_timeout_sec` (float — beyond this without `/odd_context`, set `context_valid=false`).

- [ ] **Step 1: Implement the node** — on each `/ads_mode` (or a fixed timer), assemble a `BehaviorContext` from the latest `/odd_context` (geometry) + `odd.yaml` (policy flags) + derive `in_odd` (speed within `[odd_min,odd_max]` and `lane_type==DRIVING`) + `context_valid` (fresh `/odd_context` within `odd_context_timeout_sec`), call `select_maneuver(mode, fault_class, ctx, cfg)`, publish `/mrm_maneuver`. `static_assert` enum↔msg mapping.

- [ ] **Step 2: Manual smoke** (no CARLA needed — use `ros2 topic pub`): publish a fake `/ads_mode` (mode=MRM, fault_class=SENSOR) + `/odd_context` (in_junction=true) and confirm `ros2 topic echo /mrm_maneuver` shows `CLEAR_CONFLICT_ZONE (3)`; then in_junction=false → `PROMPT_STOP (1)`.

- [ ] **Step 3: Commit** `feat(behavior): behavior_selector node + odd.yaml`.

---

### Task 6: `aeb_guard` node (thin, final gate) + `config/aeb.yaml`

**Files:** Create `mrm_aeb/src/aeb_guard_node.cpp` (executable in `CMakeLists.txt`), `config/aeb.yaml`.

**Interfaces — Consumes:** `aeb_override` (Task 3). Subscribes `/cmd_planned` (`geometry_msgs/Twist`) + `/collision_risk` (`CollisionRisk`). **Produces:** `/cmd` (`geometry_msgs/Twist`) — the FINAL control command.

**aeb.yaml keys:** `ttc_threshold` (s), `min_dist` (m), `detection_range` (m), `hit_radius` (m), `only_dynamics` (bool) — the last three configure the bridge's obstacle sensor (Task 7).

- [ ] **Step 1: Implement** — on each `/cmd_planned`, read the latest `/collision_risk`, call `aeb_override(risk, planned, cfg)`, publish `/cmd`. If `/collision_risk` is stale/absent, pass through (the collision channel being down must not brake spuriously; its own liveness is out of scope for MVP — note it).

- [ ] **Step 2: Manual smoke** (`ros2 topic pub`): publish `/cmd_planned {linear.x: 8}` + `/collision_risk {obstacle_present: true, ttc_s: 0.5}` → `ros2 topic echo /cmd` shows `linear.x: 0`; with `obstacle_present: false` → `linear.x: 8`.

- [ ] **Step 3: Commit** `feat(aeb): aeb_guard final-gate node + aeb.yaml`.

---

### Task 7: `mrm_carla_bridge` — `/odd_context` + obstacle sensor → `/collision_risk` + lateral

**Files:** Modify `mrm_carla_bridge/mrm_carla_bridge/bridge_node.py`, `package.xml`.

**Interfaces — Produces:** `/odd_context` (`OddContext`) and `/collision_risk` (`CollisionRisk`) each tick. **Consumes:** `/cmd` (unchanged topic — now sourced from `aeb_guard`). The bridge already applies `/cmd`; extend `control_map` / the apply site to use `/cmd`'s `w` for a bounded steering (CREEP lateral) instead of hard-zeroing steer.

- [ ] **Step 1: `/odd_context` publisher** — each tick, `wp = world.get_map().get_waypoint(ego.get_location())`; fill `in_junction=wp.is_junction`, `lane_type` (map `carla.LaneType` → enum), `speed_limit_mps` (`ego.get_speed_limit()/3.6`), `lane_width_m=wp.lane_width`; compute `dist_to_junction_m` and `dist_to_safe_stop_m` by walking `wp.next(step)` up to a lookahead (first `is_junction` → junction dist; first non-junction Driving run ≥ `safe_point_min_gap_m` → safe-stop dist; else −1); `shoulder_available = (wp.get_right_lane() and right.lane_type == carla.LaneType.Shoulder)`.

- [ ] **Step 2: obstacle sensor → `/collision_risk`** — spawn `sensor.other.obstacle` attached to the ego (bp params `distance=detection_range`, `hit_radius`, `only_dynamics=true`), `listen()` stashing the latest `(distance, other_actor)`; each tick publish `/collision_risk`: `obstacle_present`, `distance_m`, `ttc_s = distance / max(closing_speed, eps)` where `closing_speed = ego_speed − obstacle_forward_speed` (obstacle speed from `other_actor.get_velocity()` when available, else ego_speed). Destroy this sensor in the try/finally shutdown alongside the LiDAR.

- [ ] **Step 3: lateral apply** — in the `/cmd` → `VehicleControl` mapping, set `steer = clamp(k_steer * cmd.w, -max_steer, max_steer)` (small bounded value) instead of `0.0`, so CREEP's `w` produces a gentle edge nudge; keep brake-only-in-override behavior for throttle.

- [ ] **Step 4: Manual smoke** (CARLA up): run the bridge, `ros2 topic echo /odd_context --once` shows plausible geometry, `ros2 topic hz /collision_risk` ~20Hz; drive the ego near a spawned vehicle and confirm `/collision_risk.obstacle_present` flips true with a finite `ttc_s`. Confirm async restored on SIGINT.

- [ ] **Step 5: Commit** `feat(carla-bridge): /odd_context + obstacle-sensor /collision_risk + bounded lateral`.

---

### Task 8: `pipeline_behavior.launch.py` + full-chain smoke

**Files:** Create `mrm_bringup/launch/pipeline_behavior.launch.py` (start from `pipeline_carla.launch.py`); modify `mrm_bringup/package.xml` deps.

**Chain:** `carla_bridge` → `/odd_context`,`/carla/lidar`,`/carla/ego_speed`,`/cmd_nominal`; `fault_injector`; `safety_monitor`; `mode_manager (speed_source=ego_speed)`; `behavior_selector (odd.yaml)`; `arbiter (arbiter.yaml, → /cmd_planned)`; `aeb_guard (aeb.yaml, → /cmd)`; comms-only `synthetic_source` stub. Reuse `_resolve_executable`/`_resolve_config_dir`; keep the `TimerAction(8s)` consumer-chain delay (now also gating behavior_selector/arbiter/aeb_guard); document that `aeb_guard` sits between arbiter and the bridge on `/cmd`.

- [ ] **Step 1: Write the launch** wiring all nodes with the topic remaps above (behavior_selector params from `odd.yaml`; aeb_guard from `aeb.yaml`).
- [ ] **Step 2: Manual smoke** (CARLA up): `ros2 launch mrm_bringup pipeline_behavior.launch.py`; after ~10s confirm `/ads_mode`==NOMINAL, ego driving, `/mrm_maneuver`==NONE, `/cmd_planned` and `/cmd` both flowing. SIGINT → async restored.
- [ ] **Step 3: Commit** `feat(bringup): pipeline_behavior launch (selector + arbiter + aeb gate)`.

---

### Task 9: CARLA e2e — junction-clear + AEB-in-junction (+ deferred)

**Files:** Create `mrm_bringup/test/test_carla_behavior_e2e.py`; register `add_launch_test(test/test_carla_behavior_e2e.py TIMEOUT 200)` in `mrm_bringup/CMakeLists.txt`.

Mirror `test_carla_e2e.py`: module-scope `_CARLA_UP` probe → `@skipUnless` + launch-nothing when down; preflight CARLA async reset; poll for NOMINAL; sim-gated injection; `tearDown` restores async.

- [ ] **Step 1: Scenario `junction_clear`** — spawn the ego approaching a junction (choose a spawn point with a junction ahead; assert via `/odd_context.dist_to_junction_m`); inject LiDAR DROP just before the junction; assert `/mrm_maneuver` becomes `CLEAR_CONFLICT_ZONE`, `/carla/ego_speed` stays >0 through the junction (`in_junction` observed true then false), and the ego stops only after `in_junction` goes false → MRC.
- [ ] **Step 2: Scenario `aeb_in_junction`** — spawn a stationary vehicle in the junction; approach + inject a fault that selects CLEAR; assert `/collision_risk.obstacle_present` true, `/cmd` (final) goes to 0 (AEB override) BEFORE entering the junction (ego stops short; `in_junction` never becomes true after detection) → MRC; assert the AEB gate, not the planner, caused it (e.g. `/cmd_planned` still commands motion while `/cmd`==0 during the override window).
- [ ] **Step 3:** (optional) `deferred_to_safe_point` — comms DROP on open road with a safe point ahead → `DEFERRED_TO_SAFE_POINT`, stop near the safe point.
- [ ] **Step 4: Run** `colcon test --merge-install --packages-select mrm_bringup` (CARLA up) → green; run 2–3× for flakiness; other tests stay 0-fail. Confirm CARLA left async.
- [ ] **Step 5: Commit** `feat(bringup): CARLA behavior e2e — junction-clear + AEB-in-junction`.

---

### Task 10: `mrm_evaluator` — behavior metrics + maneuver-appropriateness verdict

**Files:** Modify `mrm_evaluator` node + its pure metrics module + tests.

- [ ] **Step 1: Failing tests** (pure metrics, pytest): `stop_location` classification (in_junction / at_safe_point / in_lane) from the recorded `/odd_context` at stop; `junction_cleared` (was in_junction during MRM, then stopped with in_junction false); `maneuver_sequence` (ordered unique `/mrm_maneuver` values); `aeb_activations` (count of `/cmd`==0 while `/cmd_planned`>0); `maneuver_verdict` (justified/questionable — e.g. justified if stop_location != in_junction). Provide concrete input arrays + expected outputs.
- [ ] **Step 2: Run → FAIL.**
- [ ] **Step 3: Implement** the metrics + extend `report.json` with `behavior: {stop_location, junction_cleared, maneuver_sequence, aeb_activations, maneuver_verdict}`. Subscribe/record `/odd_context`, `/mrm_maneuver`, `/collision_risk`, `/cmd_planned`, `/cmd`.
- [ ] **Step 4: Run → PASS** + full suite green.
- [ ] **Step 5: Commit** `feat(evaluator): behavior metrics + maneuver-appropriateness verdict`.

---

### Task 11: `SAFETY_CASE.md` — decision matrix + AEB channel (documentation)

**Files:** Create/extend `SAFETY_CASE.md` (repo root).

- [ ] **Step 1: Write the decision-matrix section** — reproduce the spec §3 cascade table (P1–P7 + DEGRADED) with, for each rule: condition, maneuver, standard reference (R157/J3016/SOTIF/26262), rationale, priority; add the §AEB independent-channel description (redundant safety mechanism, fault-independence, TTC-based, single-obstacle limitation); add a **non-transferability** note (robot low-speed "just stop" ≠ road stopping-distance/rear-end risk). Informed-prototype framing, no compliance claims.
- [ ] **Step 2: Commit** `docs(safety-case): MRM decision matrix + independent AEB channel + standards mapping`.

---

## Self-Review (against spec §1–§4, §AEB)

- **Coverage:** §1 architecture → Tasks 4–8; §2 context model → Tasks 1,5,7; §2 maneuver library → Tasks 2 (selection) + 4 (execution); §3 decision matrix → Task 2 (+ Task 11 doc); §4 fail-safe → Tasks 2 (no-context, totality), 4 (non-re-accel, staleness guard); §4 testing → Tasks 2,3,4 (unit), 9 (e2e); §4 evaluator → Task 10; §AEB → Tasks 1,3,6,7,9. Deliverables 1–6 all mapped. No gaps.
- **Placeholders:** none — pure-logic tasks carry full code; node tasks carry interfaces + concrete smoke commands (repo's M1–M3 plan convention: node glue emerges in execution, proven by smoke + e2e).
- **Type consistency:** `Maneuver` enum values 0..7 match `MrmManeuver` constants (Task 1 ↔ 2), asserted in Tasks 4 & 5; `select_maneuver` signature identical in Tasks 2/5; `aeb_override` identical in Tasks 3/6; `/cmd_planned` (arbiter out, Task 4) == `aeb_guard` in (Task 6); `/collision_risk` fields identical in Tasks 1/3/7.
- **Non-goals honored:** no lateral path planner (CREEP = bounded `w` only); AEB = single forward obstacle, TTC-based.
```
