# Obstacle Classification Oracle + Fault/Cause Taxonomy — Design Spec

**Date:** 2026-08-07
**Status:** Design approved (brainstorming). Branch `feature/obstacle-classification` off the merged MRM-behavior tip (`2ea832c`, PR #4).
**Builds on:** M1–M3 + the MRM-behavior milestone (context/ODD-aware maneuver policy + independent AEB channel).

## One-liner

Address the PR #4 review: give the independent AEB channel **obstacle classification + motion-direction awareness** (so it stops for approaching hazards and stops over-braking for receding/crossing ones), and lift the coarse `FaultClass {SENSOR, COMMS}` into a **standards-grounded, first-class typed fault/cause taxonomy** whose enumeration the arbiter/policy maps to maneuvers — the "arbiter's big role" the reviewer identified.

## Design decisions (from brainstorming; all "A")

- **Scope (Q1):** the OBSTACLE/AEB axis is fully implemented; system-level fault types are **enumerated placeholders** (enum + decision-matrix rows + docs), detection/injection deferred. Single milestone.
- **Integration (Q2):** classification is **AEB-local** (improves the independent reflex) + recorded by the evaluator; the maneuver **policy's `FaultClass` axis is typed-extended**. The AEB stays an independent reflex (defense-in-depth preserved) — obstacle info does **not** become a maneuver-policy input.
- **Obstacle classes (Q3):** 4 classes (VEHICLE/VRU/STATIC/UNKNOWN) + **projected closing-speed gate** (brake only when approaching) + **per-class conservatism** (VRU & UNKNOWN most conservative; VEHICLE/STATIC baseline).
- **Fault taxonomy grounding (Q4):** standards-derived (SAE J3016 DDT-fallback / ISO 21448 SOTIF / ISO 26262). Real fleet AEB-RCA experience informs rationale only (no NDA specifics).
- **Framing:** informed prototype; obstacle class is an **idealized classification oracle** from CARLA ground-truth (`type_id` + velocity), NOT a perception model. No compliance claims.

---

## §1 — Architecture & data flow (increment)

Existing chain unchanged in shape: `mode_manager → behavior_selector [MrmBehaviorPolicy + odd.yaml] → arbiter → /cmd_planned → aeb_guard [AebReflex] → /cmd → bridge`; bridge publishes `/odd_context` + `/collision_risk`.

Changes:
- **`mrm_carla_bridge`** — enrich `/collision_risk`: derive **obstacle class** from `evt.other_actor.type_id`, and compute **projected closing-speed** (project the obstacle velocity onto the ego-forward axis) so `ttc_s` reflects the approaching component only.
- **`mrm_aeb` (pure `AebReflex` + `aeb_guard`)** — **class-aware & direction-aware**: brake only when approaching, with per-class TTC/distance thresholds. Stays the independent final gate.
- **`mrm_behavior` / `mrm_msgs`** — extend `FaultClass` into a typed taxonomy (system-level placeholders); the decision cascade gains documented placeholder rows. **`FaultClass` is currently duplicated** (`mode_manager_fsm.hpp`, `behavior_policy.hpp`) — the `mrm_msgs/msg/AdsMode.msg` `fault_class` constants are the source of truth; both C++ enums mirror them and are locked with `static_assert` (consolidate the drift as part of this work).
- **`mrm_evaluator`** — record obstacle class + closing-speed + the AEB cause; extend the maneuver-appropriateness verdict.
- **`SAFETY_CASE.md`** — document both taxonomies + the full cause×maneuver matrix (implemented rows + placeholder rows).

**Boundary preserved:** FSM = when; policy = which maneuver (from a richer typed fault axis); arbiter = how; **AEB = independent 4th channel** (now classification-aware, still not routed through the policy).

---

## §2 — Obstacle classification + AEB (implemented)

**`CollisionRisk.msg` (extend):**
```
std_msgs/Header header
bool obstacle_present
float32 distance_m
float32 ttc_s                 # from PROJECTED closing-speed (approaching component); LARGE if not approaching
float32 closing_speed_mps     # NEW: projected closing speed (>0 = approaching); observability
uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_VRU=2
uint8 CLASS_STATIC=3
uint8 obstacle_class          # NEW
```

**Bridge classification + projection:**
- `type_id` → class: `vehicle.*` → VEHICLE; `walker.*` → VRU; a hit actor that is neither (or a static prop) → STATIC; no resolvable actor → UNKNOWN.
- Projected closing-speed: `closing = dot(v_ego − v_obstacle, ego_forward_unit)` (positive = closing). `ttc_s = distance / max(closing, eps)`; if `closing <= eps` (receding/parallel) → `ttc_s = LARGE`, and (with `obstacle_present` still true for the record) the AEB will not fire on TTC. `distance_m` still published for the distance gate.

**Pure `AebReflex` (extend to per-class):**
```cpp
struct AebCfg {
  // per-class thresholds; index by obstacle_class (0..3)
  float ttc_threshold[4];   // s
  float min_dist[4];        // m
};
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg);
// brake (v=0, hold w) iff r.obstacle_present
//   AND r.closing_speed_mps > 0                       (approaching only)
//   AND (r.ttc_s < ttc_threshold[class] OR r.distance_m < min_dist[class]);
// else pass planned through.
```
- **Per-class conservatism:** VRU and UNKNOWN get the largest `ttc_threshold`/`min_dist` (brake earliest); VEHICLE and STATIC use the baseline. UNKNOWN-conservative is the fail-safe default.
- Pure, stateless, exhaustively unit-tested: per-class boundaries (`ttc==threshold`, `dist==min_dist`), approaching vs receding vs crossing (via `closing_speed_mps`), UNKNOWN ≥ VEHICLE conservatism, pass-through when not approaching, independence (override wins over any planned cmd).

**`aeb.yaml`:** per-class `ttc_threshold` + `min_dist` (base values + VRU/UNKNOWN multipliers).

---

## §3 — Fault/cause taxonomy + decision matrix (scaffold)

**Extend `FaultClass`** (`AdsMode.msg` `fault_class` constants + both C++ enums + `static_assert`):
```
FC_NONE=0  FC_SENSOR=1  FC_COMMS=2                    # existing (implemented)
FC_LOCALIZATION_LOSS=3  FC_PLANNING_FAILURE=4         # NEW (enumerated placeholders)
FC_CONTROL_ACTUATOR_FAULT=5  FC_COMPUTE_POWER_FAULT=6
FC_MAP_MISMATCH=7  FC_PREDICTION_FAILURE=8
```
- Grounded: each mapped to a J3016 DDT-fallback / SOTIF / 26262 rationale.
- **Decision cascade placeholder rows:** the pure `select_maneuver` gains, for each new `FaultClass`, a documented default maneuver (severity-appropriate — e.g. LOCALIZATION_LOSS/PLANNING_FAILURE → PROMPT_STOP, CONTROL_ACTUATOR_FAULT → EMERGENCY_STOP), each with a standard-ref comment. **Never produced at runtime** (the FSM/monitor do not detect/inject them); exercised **only by unit tests** (enum value → expected maneuver). The existing P7 EMERGENCY_STOP remains the total safety-net.
- **`SAFETY_CASE.md`:** two taxonomies — (a) obstacle-cause (VEHICLE/VRU/STATIC/UNKNOWN, AEB axis) and (b) system-level fault (the extended `FaultClass`) — plus the **full cause×maneuver matrix** with implemented rows (SENSOR/COMMS + AEB obstacle handling) and clearly-marked **placeholder** rows (system-level). Standard references per rule; real-RCA as rationale only.

---

## §4 — Evaluator, testing, deliverables, non-goals

**Evaluator (`mrm_evaluator`):** record `obstacle_class`, `closing_speed_mps`, and the AEB cause in the `report.json` behavior block; extend the maneuver-appropriateness verdict — e.g. an AEB activation against an **approaching VRU** = justified; a brake against a **receding vehicle** = false-positive (the §2 directional fix should drive these to zero). This continues the AEB-RCA-verdict thread.

**Testing:**
- **Pure `AebReflex`** — exhaustive gtest per §2 (classes × approaching/receding × boundaries × unknown-conservative × independence).
- **Pure `MrmBehaviorPolicy`** — add cases for each new placeholder `FaultClass` → expected maneuver; existing cascade unaffected.
- **CARLA e2e (1–2, extend `test_carla_behavior_e2e` patterns; CARLA-down skip):**
  1. **receding-vehicle-no-brake** — a lead vehicle moving away faster than ego → `closing_speed_mps <= 0` → **AEB does NOT fire** (proves the §2 over-brake fix); ego continues.
  2. **VRU-approaching-earlier-brake** — a walker approaching the ego path → classified VRU → brakes at the VRU (larger) threshold, earlier than the VEHICLE baseline would.
- Full suite must stay green (baseline 99).

**Deliverables:**
1. `mrm_msgs` — `CollisionRisk` (+`closing_speed_mps`, +`obstacle_class`), `AdsMode` (+ system-level `fault_class` constants).
2. `mrm_carla_bridge` — `type_id`→class + projected closing-speed.
3. `mrm_aeb` — per-class, direction-aware `AebReflex` + `aeb.yaml`.
4. `mrm_behavior` — extended `FaultClass` + placeholder cascade rows + `FaultClass` dedup/sync (`static_assert`).
5. `mrm_evaluator` — obstacle-cause recording + verdict extension.
6. `SAFETY_CASE.md` — two taxonomies + full cause×maneuver matrix.
7. Exhaustive unit tests + 1–2 CARLA e2e.

## Scope boundaries / non-goals

- **No perception model** — obstacle class/velocity is an idealized oracle from CARLA ground-truth (`type_id`, velocity vector). Vision (YOLO/segmentation/tracking) is deliberately out of scope (commodity; dilutes the safety/behavior focus; GPU contention). A real perception channel, if ever wanted, is a separate repo.
- **System-level faults enumerated only** — `FaultClass` gains typed placeholders + matrix rows + docs; detection/injection/FSM handling for them is deferred to a future milestone.
- **No interaction-type classification** — object class + motion direction only; cut-in / cross-traffic pattern recognition is out of scope.
- **Parameter tuning still deferred (②)** — AEB/monitor/behavior parameters remain hand-set defaults; systematic CARLA parameter sweeps (incl. the `min_dist`-too-short finding) are a separate follow-up.

## File structure (delta)

```
config/aeb.yaml                                   # MODIFY: per-class ttc_threshold + min_dist
SAFETY_CASE.md                                    # EXTEND: obstacle + system-level taxonomies + cause×maneuver matrix
ros2_ws/src/
  mrm_msgs/msg/CollisionRisk.msg                  # MODIFY: +closing_speed_mps, +obstacle_class(+enum)
  mrm_msgs/msg/AdsMode.msg                         # MODIFY: +FC_* system-level constants
  mrm_carla_bridge/mrm_carla_bridge/bridge_node.py # MODIFY: type_id->class + projected closing-speed
  mrm_aeb/include/mrm_aeb/aeb_reflex.hpp           # MODIFY: per-class AebCfg + direction gate
  mrm_aeb/src/aeb_reflex.cpp, aeb_guard_node.cpp   # MODIFY
  mrm_aeb/test/test_aeb_reflex.cpp                 # MODIFY: class/direction cases
  mrm_behavior/include/.../behavior_policy.hpp      # MODIFY: extend FaultClass (+static_assert)
  mrm_behavior/src/behavior_policy.cpp              # MODIFY: placeholder rows
  mrm_behavior/test/test_behavior_policy.cpp        # MODIFY: placeholder-row cases
  mrm_mode_manager/include/.../mode_manager_fsm.hpp # MODIFY: FaultClass sync (dedup)
  mrm_evaluator/…                                   # MODIFY: cause recording + verdict
  mrm_bringup/test/test_carla_behavior_e2e.py       # MODIFY/ADD: receding + VRU scenarios
```
