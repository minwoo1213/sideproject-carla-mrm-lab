# Obstacle Classification + Fault/Cause Taxonomy — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Give the independent AEB channel obstacle classification + motion-direction awareness (brake for approaching hazards, stop over-braking for receding/crossing), and lift `FaultClass` into a standards-grounded typed taxonomy with placeholder decision-matrix rows.

**Architecture:** Increment on the merged MRM-behavior chain. `mrm_carla_bridge` classifies obstacles (CARLA `type_id`, an idealized oracle) + publishes projected closing-speed on `/collision_risk`; the pure `AebReflex` becomes per-class + direction-aware; `FaultClass` gains typed system-level placeholders exercised by unit tests only. AEB stays the independent final gate.

**Tech Stack:** ROS2 Jazzy, C++17 (gtest), Python (evaluator), CARLA 0.9.16 client, `colcon build --merge-install`, launch_testing. Spec: `docs/superpowers/specs/2026-08-07-obstacle-classification-taxonomy-design.md`. Branch `feature/obstacle-classification` off `2ea832c`.

## Global Constraints

- Build with the clean-shell recipe: `env -i HOME="$HOME" PATH="/usr/local/bin:/usr/bin:/bin" bash -lc 'source /opt/ros/jazzy/setup.bash && cd ~/projects/carla-mrm-lab/ros2_ws && colcon build --merge-install && source install/setup.bash && <cmd>'`. NEVER isolated. Baseline before this milestone: **99 tests, 0 failures** — keep it green (new unit tests add to the count).
- carla client on standard user-site; a CARLA server (compose) must be up+healthy for T3/T6. Keep CARLA up; if wedged/segfaulted: `docker --context default compose -f carla/docker-compose.yml up -d --wait`; teardown live runs via SIGINT (never `kill -9`).
- ros2-run gotcha: ament_python console_scripts install to `install/bin/`; launch uses `_resolve_executable()`; CARLA bridge console_script is `carla_bridge_node`.
- Pure classes (`aeb_reflex.hpp`, `behavior_policy.hpp`) carry ZERO ROS/CARLA includes. Lock enum↔message constants with `static_assert`. No magic numbers (YAML). English identifiers.
- Fail-safe: AEB brakes only when approaching (`closing_speed_mps > 0`); UNKNOWN class is treated most-conservatively; the policy's P7 EMERGENCY_STOP safety-net is unchanged.
- Informed-prototype framing: obstacle class is a ground-truth oracle, not perception. No compliance claims.
- Commit each task; trailer `Co-Authored-By: Claude Opus 4.8 (1M context) <noreply@anthropic.com>`.

---

### Task 1: `mrm_msgs` — CollisionRisk (+class, +closing) and AdsMode (+system-level fault constants)

**Files:** Modify `ros2_ws/src/mrm_msgs/msg/CollisionRisk.msg`, `ros2_ws/src/mrm_msgs/msg/AdsMode.msg`. (No CMakeLists change — the msgs are already registered.)

**Interfaces — Produces:** the extended message fields consumed by T2–T5.

- [ ] **Step 1: Extend `CollisionRisk.msg`** to exactly:
```
std_msgs/Header header
bool obstacle_present
float32 distance_m
float32 ttc_s
float32 closing_speed_mps
uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_VRU=2
uint8 CLASS_STATIC=3
uint8 obstacle_class
```

- [ ] **Step 2: Extend `AdsMode.msg`** — after the existing `FC_NONE=0 FC_SENSOR=1 FC_COMMS=2` constants (keep `uint8 fault_class` where it is), add:
```
uint8 FC_LOCALIZATION_LOSS=3
uint8 FC_PLANNING_FAILURE=4
uint8 FC_CONTROL_ACTUATOR_FAULT=5
uint8 FC_COMPUTE_POWER_FAULT=6
uint8 FC_MAP_MISMATCH=7
uint8 FC_PREDICTION_FAILURE=8
```

- [ ] **Step 3: Build + verify** (introspect via python; `ros2 interface show` is unreliable under `env -i`):
Run (clean-shell recipe): `colcon build --merge-install --packages-select mrm_msgs && source install/setup.bash && cd /tmp && python3 -c "from mrm_msgs.msg import CollisionRisk, AdsMode; print(CollisionRisk.CLASS_VRU, CollisionRisk().closing_speed_mps, AdsMode.FC_PREDICTION_FAILURE)"`
Expected: prints `2 0.0 8`.

- [ ] **Step 4: Full-suite no-regression** — `colcon build --merge-install && colcon test --merge-install && colcon test-result` → still 0 failures (count may shift as dependents rebuild).

- [ ] **Step 5: Commit** `feat(msgs): CollisionRisk obstacle_class+closing_speed; AdsMode system-level fault constants`.

---

### Task 2: `mrm_aeb` — per-class, direction-aware `AebReflex` (TDD)

**Files:** Modify `mrm_aeb/include/mrm_aeb/aeb_reflex.hpp`, `src/aeb_reflex.cpp`, `test/test_aeb_reflex.cpp`, `src/aeb_guard_node.cpp`; `config/aeb.yaml`.

**Interfaces — Consumes:** `CollisionRisk` fields (Task 1). **Produces:**
```cpp
// aeb_reflex.hpp — NO ROS/CARLA includes
namespace mrm {
struct CollisionRisk {   // mirrors mrm_msgs/CollisionRisk (node translates)
  bool obstacle_present = false;
  float distance_m = 1e9f;
  float ttc_s = 1e9f;
  float closing_speed_mps = 0.0f;
  uint8_t obstacle_class = 0;   // 0=UNKNOWN 1=VEHICLE 2=VRU 3=STATIC
};
struct Cmd { float v = 0.0f; float w = 0.0f; };
struct AebCfg { float ttc_threshold[4]; float min_dist[4]; };   // indexed by obstacle_class
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg);
}
```

- [ ] **Step 1: Failing tests** — replace/extend `test_aeb_reflex.cpp`. Use a cfg where VRU(2)+UNKNOWN(0) are most conservative:
```cpp
#include <gtest/gtest.h>
#include "mrm_aeb/aeb_reflex.hpp"
using namespace mrm;
// index: [UNKNOWN, VEHICLE, VRU, STATIC]
static const AebCfg CFG{ {2.5f, 1.5f, 3.0f, 1.5f}, {6.0f, 3.0f, 8.0f, 3.0f} };
static CollisionRisk risk(bool present, float dist, float closing, uint8_t cls) {
  CollisionRisk r; r.obstacle_present=present; r.distance_m=dist; r.closing_speed_mps=closing;
  r.obstacle_class=cls; r.ttc_s = closing>0.0f ? dist/closing : 1e9f; return r; }

TEST(Aeb, NoObstaclePassThrough){ EXPECT_FLOAT_EQ(aeb_override(risk(false,50,8,1), Cmd{8,0.2f}, CFG).v, 8.0f); }
TEST(Aeb, RecedingDoesNotBrake){ // closing<=0 => never brake even if close
  EXPECT_FLOAT_EQ(aeb_override(risk(true,2.0f,-1.0f,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, ApproachingVehicleTtcBrakes){ // ttc = 10/8 = 1.25 < 1.5
  Cmd o=aeb_override(risk(true,10,8,1), Cmd{8,0.2f}, CFG); EXPECT_FLOAT_EQ(o.v,0.0f); EXPECT_FLOAT_EQ(o.w,0.2f); }
TEST(Aeb, VehicleTtcAboveThresholdPasses){ // ttc = 20/8 = 2.5 > 1.5
  EXPECT_FLOAT_EQ(aeb_override(risk(true,20,8,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, VruBrakesEarlierThanVehicle){ // ttc=2.5: VRU thr 3.0 => brake; VEHICLE thr 1.5 => pass
  EXPECT_FLOAT_EQ(aeb_override(risk(true,20,8,2), Cmd{8,0}, CFG).v, 0.0f);
  EXPECT_FLOAT_EQ(aeb_override(risk(true,20,8,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, DistanceGateApproachingOnly){ // dist 2 < min_dist, but only when approaching
  EXPECT_FLOAT_EQ(aeb_override(risk(true,2.0f,0.5f,1), Cmd{8,0}, CFG).v, 0.0f);   // approaching -> brake
  EXPECT_FLOAT_EQ(aeb_override(risk(true,2.0f,-0.5f,1), Cmd{8,0}, CFG).v, 8.0f); } // receding -> pass
TEST(Aeb, UnknownAtLeastAsConservativeAsVehicle){
  EXPECT_GE(CFG.ttc_threshold[0], CFG.ttc_threshold[1]); EXPECT_GE(CFG.min_dist[0], CFG.min_dist[1]); }
TEST(Aeb, TtcAtThresholdPasses){ // strict < ; ttc=12/8=1.5 == VEHICLE thr
  EXPECT_FLOAT_EQ(aeb_override(risk(true,12,8,1), Cmd{8,0}, CFG).v, 8.0f); }
TEST(Aeb, IndependenceOverridesAnyPlanned){
  EXPECT_FLOAT_EQ(aeb_override(risk(true,5,8,2), Cmd{99,5}, CFG).v, 0.0f); }
```

- [ ] **Step 2: Run → FAIL** (signature/logic changed): `colcon build --merge-install --packages-select mrm_aeb` then run the gtest → failing.

- [ ] **Step 3: Implement `aeb_reflex.cpp`:**
```cpp
#include "mrm_aeb/aeb_reflex.hpp"
namespace mrm {
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg) {
  const int c = (r.obstacle_class < 4) ? r.obstacle_class : 0;   // clamp; unknown-index=0
  const bool approaching = r.closing_speed_mps > 0.0f;
  if (r.obstacle_present && approaching &&
      (r.ttc_s < cfg.ttc_threshold[c] || r.distance_m < cfg.min_dist[c]))
    return Cmd{0.0f, planned.w};                                 // hard brake, hold steer
  return planned;
}
}
```

- [ ] **Step 4: Update `aeb_guard_node.cpp` + `config/aeb.yaml`** — node reads per-class params (arrays or `ttc_threshold_unknown/_vehicle/_vru/_static` + `min_dist_*`) into `AebCfg`, translates the `mrm_msgs/CollisionRisk` (incl. `closing_speed_mps`, `obstacle_class`) into the pure struct, calls `aeb_override`. `aeb.yaml` carries the per-class values matching the test cfg intent (VRU/UNKNOWN most conservative). Keep the `static_assert`s mapping `CollisionRisk::CLASS_*` to the class indices.

- [ ] **Step 5: Run → PASS** + full suite green (`colcon test --merge-install`).

- [ ] **Step 6: Commit** `feat(aeb): per-class, direction-aware AebReflex (brake only when approaching)`.

---

### Task 3: `mrm_carla_bridge` — obstacle class + projected closing-speed

**Files:** Modify `mrm_carla_bridge/mrm_carla_bridge/bridge_node.py`.

**Interfaces — Produces:** `/collision_risk` now carries `obstacle_class` + `closing_speed_mps`; `ttc_s` computed from the projected closing component.

- [ ] **Step 1: Implement** — in the `/collision_risk` publish path (currently ~line 646–665):
  - Class from the stashed `other_actor`: `type_id.startswith("vehicle.")` → `CLASS_VEHICLE`; `startswith("walker.")` → `CLASS_VRU`; else if an actor exists → `CLASS_STATIC`; no actor / no detection → `CLASS_UNKNOWN`.
  - Projected closing-speed: build the ego forward unit vector from `ego.get_transform().get_forward_vector()`; `rel = v_ego − v_obstacle` (carla.Vector3D); `closing = rel·forward` (dot). Publish `closing_speed_mps = closing`; `ttc_s = distance / max(closing, eps)` if `closing > eps` else a large constant. When `obstacle_present` is false, publish `obstacle_class=CLASS_UNKNOWN`, `closing_speed_mps=0.0`, `ttc_s=LARGE`, `distance_m=detection_range`.

- [ ] **Step 2: Manual smoke** (CARLA up): run the bridge; spawn a lead vehicle AHEAD moving away → `ros2 topic echo /collision_risk --once` shows `obstacle_class: 1`, `closing_speed_mps <= 0`, large `ttc_s` (proves receding not flagged as imminent); spawn a stationary vehicle ahead while ego approaches → `closing_speed_mps > 0`, finite `ttc_s`. Confirm async restored on SIGINT.

- [ ] **Step 3: Commit** `feat(carla-bridge): obstacle class (type_id) + projected closing-speed on /collision_risk`.

---

### Task 4: `mrm_behavior` — extend `FaultClass` taxonomy + placeholder cascade rows (+ dedup)

**Files:** Modify `mrm_behavior/include/mrm_behavior/behavior_policy.hpp`, `src/behavior_policy.cpp`, `test/test_behavior_policy.cpp`; `mrm_mode_manager/include/mrm_mode_manager/mode_manager_fsm.hpp`.

**Interfaces — Consumes:** `AdsMode` FC_* constants (Task 1). **Produces:** extended `mrm::FaultClass` + placeholder maneuver mappings.

- [ ] **Step 1: Extend the enum** in `behavior_policy.hpp` AND `mode_manager_fsm.hpp` identically:
```cpp
enum class FaultClass { NONE, SENSOR, COMMS,
                        LOCALIZATION_LOSS, PLANNING_FAILURE, CONTROL_ACTUATOR_FAULT,
                        COMPUTE_POWER_FAULT, MAP_MISMATCH, PREDICTION_FAILURE };
```
Add `static_assert`s (in a .cpp translation unit that includes both `mrm_msgs/msg/ads_mode.hpp` and the enum — e.g. `mode_manager_node.cpp` and `arbiter_node.cpp` already do this pattern) mapping each `FaultClass` value to its `AdsMode::FC_*` constant (0..8).

- [ ] **Step 2: Failing tests** — add to `test_behavior_policy.cpp` (the cascade in MRM must return a documented placeholder maneuver for each new fault; use a valid context so P1/P2 don't pre-empt):
```cpp
static BehaviorContext validCtx(){ BehaviorContext c; c.context_valid=true; c.in_odd=true; return c; }
TEST(Policy, LocalizationLossPromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::LOCALIZATION_LOSS, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
TEST(Policy, PlanningFailurePromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::PLANNING_FAILURE, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
TEST(Policy, ControlActuatorFaultEmergency){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::CONTROL_ACTUATOR_FAULT, validCtx(), BehaviorCfg{8.0f}), Maneuver::EMERGENCY_STOP); }
TEST(Policy, ComputePowerFaultEmergency){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::COMPUTE_POWER_FAULT, validCtx(), BehaviorCfg{8.0f}), Maneuver::EMERGENCY_STOP); }
TEST(Policy, MapMismatchPromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::MAP_MISMATCH, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
TEST(Policy, PredictionFailurePromptStop){ EXPECT_EQ(select_maneuver(Mode::MRM, FaultClass::PREDICTION_FAILURE, validCtx(), BehaviorCfg{8.0f}), Maneuver::PROMPT_STOP); }
```
(These verify existing SENSOR/COMMS cascade is unaffected; only the placeholder rows are added.)

- [ ] **Step 3: Run → FAIL** (new enum values fall through to P7 EMERGENCY_STOP, so PROMPT_STOP cases fail).

- [ ] **Step 4: Implement placeholder rows** in `behavior_policy.cpp` — before the P7 safety-net, add (with standard-ref comments):
```cpp
  // System-level fault placeholders (ENUMERATED taxonomy; never produced at runtime —
  // no detection/injection yet. Severity-appropriate default per J3016/SOTIF/26262.)
  switch (fc) {
    case FaultClass::CONTROL_ACTUATOR_FAULT:            // actuation compromised -> hardest stop
    case FaultClass::COMPUTE_POWER_FAULT:
      return Maneuver::EMERGENCY_STOP;
    case FaultClass::LOCALIZATION_LOSS:                 // pose/plan trust lost -> controlled prompt stop
    case FaultClass::PLANNING_FAILURE:
    case FaultClass::MAP_MISMATCH:
    case FaultClass::PREDICTION_FAILURE:
      return Maneuver::PROMPT_STOP;
    default: break;
  }
```
(Place this after the SENSOR row and before the final `return Maneuver::EMERGENCY_STOP;` P7 net.)

- [ ] **Step 5: Run → PASS** + full suite green.

- [ ] **Step 6: Commit** `feat(behavior): typed system-level FaultClass taxonomy + placeholder cascade rows`.

---

### Task 5: `mrm_evaluator` — obstacle-cause recording + verdict extension

**Files:** Modify `mrm_evaluator/mrm_evaluator/metrics.py` + `evaluator_node.py` + `test/`.

- [ ] **Step 1: Failing pure-metrics tests** (pytest) — concrete arrays:
  - `aeb_false_positive_count(records)` — count AEB activations (`/cmd`==0 while `/cmd_planned`>0) where the concurrent `/collision_risk.closing_speed_mps <= 0` (braked for a non-approaching obstacle). Input: a list of dicts; expect e.g. `2`.
  - `obstacle_class_histogram(records)` — count `/collision_risk.obstacle_class` occurrences while `obstacle_present`. Expect a dict `{VEHICLE: n, VRU: m, ...}`.
  - Extend `maneuver_verdict` to mark an AEB activation against an approaching VRU as `justified` and a brake against a receding obstacle as `questionable`. Provide concrete inputs + expected verdict strings.

- [ ] **Step 2: Run → FAIL.**
- [ ] **Step 3: Implement** the metrics; record `/collision_risk` (`obstacle_class`, `closing_speed_mps`) in `evaluator_node.py`; add an `obstacle` sub-block to `report.json` behavior section (`class_histogram`, `aeb_false_positives`).
- [ ] **Step 4: Run → PASS** + full suite green.
- [ ] **Step 5: Commit** `feat(evaluator): obstacle-cause metrics + false-positive AEB verdict`.

---

### Task 6: CARLA e2e — receding-no-brake + VRU-approaching

**Files:** Modify `mrm_bringup/test/test_carla_behavior_e2e.py` (add two scenarios; already registered via `add_launch_test`).

- [ ] **Step 1: Scenario `receding_vehicle_no_brake`** — spawn a lead vehicle ahead set to drive AWAY faster than the ego (or ego stationary/slow); assert `/collision_risk.obstacle_class==CLASS_VEHICLE`, `closing_speed_mps <= 0`, and that `/cmd` is NEVER forced to 0 by the AEB while the obstacle is receding (ego keeps its planned motion). Proves the §2 over-brake fix.
- [ ] **Step 2: Scenario `vru_approaching_earlier_brake`** — spawn a walker on/entering the ego path; assert `/collision_risk.obstacle_class==CLASS_VRU`, `closing_speed_mps>0`, and `/cmd`→0 (AEB fires); assert it fires at a distance/ttc consistent with the VRU (larger) threshold. Use the sim-progress-gated + skip-when-down + async-restore patterns already in the file.
- [ ] **Step 3: Run** `colcon test --merge-install --packages-select mrm_bringup` (CARLA up) → green; run 2–3× for flakiness; other tests stay 0-fail; CARLA left async.
- [ ] **Step 4: Commit** `feat(bringup): CARLA e2e — receding-no-brake + VRU-approaching AEB`.

---

### Task 7: `SAFETY_CASE.md` — two taxonomies + full cause×maneuver matrix

**Files:** Modify `SAFETY_CASE.md`.

- [ ] **Step 1: Document** — add (a) the **obstacle-cause taxonomy** (VEHICLE/VRU/STATIC/UNKNOWN; per-class AEB conservatism + the approaching-only gate; idealized-oracle disclaimer) and (b) the **system-level fault taxonomy** (the extended `FaultClass`, each with a J3016/SOTIF/26262 rationale). Add/extend the **cause×maneuver matrix**: implemented rows (SENSOR/COMMS from the behavior milestone) + the new **placeholder rows** (each system-level fault → its default maneuver), with placeholder rows explicitly labeled "enumerated; detection/injection deferred." Note real fleet AEB-RCA experience as rationale only (no NDA specifics). Informed-prototype framing (no compliance claims).
- [ ] **Step 2: Full suite** — `colcon test --merge-install` confirms 0 failures unaffected (docs-only).
- [ ] **Step 3: Commit** `docs(safety-case): obstacle + system-level taxonomies + full cause×maneuver matrix`.

---

## Self-Review (against spec §1–§4)

- **Coverage:** §1 arch → T1–T5; §2 obstacle classification + AEB → T1 (msg), T2 (reflex), T3 (bridge); §3 fault taxonomy → T1 (constants), T4 (enum+rows), T7 (matrix); §4 evaluator → T5, testing → T2/T4 (unit) + T6 (e2e), deliverables 1–7 all mapped, non-goals honored (oracle not perception; system-faults enumerated-not-injected; param tuning deferred).
- **Placeholders:** none — pure stars (msgs, AebReflex, FaultClass rows) carry full code; bridge/evaluator/e2e/doc carry interfaces + concrete smoke/assert steps (repo M1–behavior convention).
- **Type consistency:** `CollisionRisk` fields identical T1↔T2↔T3↔T5; `obstacle_class` 0..3 (UNKNOWN/VEHICLE/VRU/STATIC) consistent across msg + `AebCfg[4]` indexing + bridge mapping + e2e asserts; `AebCfg{ttc_threshold[4], min_dist[4]}` identical T2 header↔tests↔node; `FaultClass` 0..8 identical across both enums + `AdsMode` FC_* constants (T1) + static_asserts (T4); `aeb_override`/`select_maneuver` signatures unchanged in arity.
