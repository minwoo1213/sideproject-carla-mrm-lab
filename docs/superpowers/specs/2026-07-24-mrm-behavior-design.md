# MRM Behavior Layer — Design Spec

**Date:** 2026-07-24
**Status:** Design approved (brainstorming); pending implementation plan.
**Builds on:** M1 (safety pipeline), M2 (remote-ops), M3 (CARLA integration). Branch `feature/mrm-behavior` (off M3 tip `43f86a7`).

## One-liner

Replace the MVP arbiter's fixed fallback (prompt-stop for sensor loss / time-based deferred-stop for comms loss, always straight-line) with a **context/ODD-aware Minimal-Risk-Maneuver (MRM) selection layer**: a pure, standards-grounded decision policy that, given the fault class + the current ODD/road context + ego state, selects the appropriate minimal-risk maneuver from a library — so the vehicle "clears the junction before stopping" instead of halting dead in a conflict zone, defers to a defined safe-stop point when perception is intact, and stops promptly when it is not.

## Why this milestone

The current system correctly decides **when** to act (Mode Manager FSM) and executes a **single** actuation profile (Arbiter). But "always stop in-lane, immediately" is not the universally-safe minimal-risk maneuver — stopping dead in an intersection can be more dangerous than clearing it. Real ADS choose the maneuver from context (SAE J3016 DDT-fallback / minimal risk condition; UNECE R157 MRM; ISO 21448 SOTIF; ISO 26262 safe-state). This milestone builds the **behavior/decision layer** the original spec (§6) envisioned but the MVP stubbed — and it is the project's clearest demonstration of planning/behavior competence.

**Framing:** informed prototype, NOT a compliance claim. Standards are cited as design rationale, not conformance.

## Design center of gravity (decisions from brainstorming)

- **Rule/policy depth over maneuver breadth** — the star is a deep, standards-grounded decision policy; executed maneuvers are in-lane-centric.
- **Context = hybrid** — geometric context from the CARLA map API (runtime), non-geometric policy from YAML config.
- **6 maneuvers + a DEGRADED baseline** (see §2).
- **Standards-grounded decision matrix** as a first-class artifact (R157 / J3016 / SOTIF / 26262 mapping).
- **Verification = exhaustive table-driven unit tests + a representative CARLA e2e subset (2–3).**
- **Architecture = 3-layer with a pure policy** (Approach A).

---

## §1 — Architecture & data flow

```
mode_manager  ──/ads_mode (mode, fault_class)──┐
carla_bridge  ──/odd_context (map geometry)────┤
carla_bridge  ──/carla/ego_speed───────────────┤
                                               ▼
                                   behavior_selector node
                            [ pure MrmBehaviorPolicy + odd.yaml ]
                                               │
                                  /mrm_maneuver (maneuver id + params)
                                               ▼
                              arbiter (extended: execute maneuver profile)
                                               │
                                        /cmd_planned (v, w)
                                               ▼
carla_bridge ──/collision_risk (obstacle sensor)──▶ aeb_guard [pure AebReflex]
                                               │   TTC<thr → hard-brake override
                                        /cmd (v, w) ──▶ carla_bridge
```

**New package `mrm_behavior` (C++):**
- **Pure `MrmBehaviorPolicy`** — `select(mode, fault_class, OddContext, EgoState, time_in_mrm) → Maneuver{id, params}`. Zero ROS/CARLA deps. Table-driven decision matrix. **Pure, stateless, re-evaluated every tick** → exhaustively unit-testable, 1:1 with the matrix doc.
- **Thin `behavior_selector` node** — subscribes `/ads_mode`, `/odd_context`, `/carla/ego_speed`; loads `odd.yaml` (policy flags); calls the pure policy; publishes `/mrm_maneuver`.

**New package `mrm_aeb` (C++, independent safety channel — defense-in-depth):**
- **Pure `AebReflex`** — `override(collision_risk, planned_cmd) → cmd`. If `TTC < ttc_threshold` (or `dist < min_dist`), override with a hard brake (`v=0` → maximum available brake); else pass `planned_cmd` through untouched. Zero coupling to the behavior policy or the LiDAR channel → exhaustively unit-testable.
- **Thin `aeb_guard` node** — the FINAL gate on the control path: subscribes `/cmd_planned` + `/collision_risk`, publishes `/cmd`. Independent of the behavior policy AND the (possibly lost) LiDAR — its collision input is a separate obstacle sensor.

**Modified:**
- `mrm_carla_bridge` — each tick, query the CARLA map API (`get_waypoint`, etc.) → publish `/odd_context`; **attach a `sensor.other.obstacle` (independent of the LiDAR) → publish `/collision_risk` (distance, TTC, obstacle present)**; apply the `/cmd` `w` (lateral offset) to `VehicleControl` (currently steer is hard-zeroed; allow a bounded lateral for CREEP).
- `mrm_arbiter` — consume `/mrm_maneuver`; execute the selected maneuver's longitudinal/lateral profile (reuse & extend the existing jerk-limited logic); **publish `/cmd_planned`** (was `/cmd` — the AEB gate now produces the final `/cmd`); add a `/mrm_maneuver` staleness guard (fail-safe brake).
- `mrm_msgs` — new `OddContext`, `MrmManeuver`, `CollisionRisk` messages.

**Unchanged:** `mode_manager` FSM (when: NOMINAL/DEGRADED/MRM/MRC + MRM-commit), `safety_monitor`, `fault_injector`.

**Responsibility boundary (preserves the spec's "two clean state machines" credibility point):** the FSM owns **when** (mode transitions + MRM-commit); the behavior_selector owns **which maneuver** (only within DEGRADED/MRM); the arbiter owns **how** (execution). Maneuvers are re-selected each tick, so as the ego progresses (e.g., clears a junction) the policy naturally transitions the maneuver — while the FSM's MRM-commit is untouched. **Beyond this planner chain, the AEB gate is a fourth, INDEPENDENT channel** — a downstream reflex that can override any planned command with a hard brake and, by design, does not depend on the behavior policy or the (possibly lost) LiDAR (its collision input is a separate obstacle sensor). This is the defense-in-depth / redundancy point (see §AEB).

---

## §2 — ODD/context model + maneuver library

**`/odd_context` (published by the bridge from the CARLA map, per tick — pure geometry):**

| Field | Source |
|---|---|
| `in_junction` (bool) | `waypoint.is_junction` |
| `dist_to_junction_m` (float) | distance to next junction ahead (−1 = none within lookahead) |
| `lane_type` (enum: Driving/Shoulder/Sidewalk/…) | `waypoint.lane_type` |
| `speed_limit_mps` (float) | map |
| `dist_to_safe_stop_m` (float) | bridge-computed distance to the next "safe-stop candidate" (non-junction, drivable lane, ≥ min straight length; −1 if none within lookahead) |
| `shoulder_available` (bool) | right adjacent lane is Shoulder (`get_right_lane`) |
| `lane_width_m`, `lane_offset_m` (float) | for the CREEP lateral offset |

**`odd.yaml` (loaded by behavior_selector — non-geometric policy):**
- `comms_critical` — whether comms loss is safety-critical in this ODD (escalates to prompt). MVP: a flag / zone list.
- `sensor_redundancy` — assumed residual sensing; gates **DEGRADED** behavior (`none` → cautious REDUCED_SPEED_CONTINUE; `radar+camera` → LIMP permitted). In **MRM** (sensor LOST) it does not apply — sensor loss always → PROMPT_STOP.
- `prefer_shoulder` (bool) — when a shoulder is available, prefer CREEP_TO_SHOULDER_EDGE over an in-lane stop.
- `seek_safe_exit` (bool) — in DEGRADED, limp toward a safe exit (LIMP_TO_SAFE_EXIT) vs slow in-place (REDUCED_SPEED_CONTINUE).
- `odd_bounds` — speed/road-type ODD boundary (outside → force stop).
- tunables: `safe_point_min_gap_m`, `junction_clear_margin_m`, `creep_lateral_offset_m`, `reduced_speed_mps`, per-maneuver `decel`/`jerk`, `emergency_decel`, context-transition `debounce`.

The selector assembles a resolved `OddContext` struct (geometry + config + fault + ego state) and passes it to the pure policy.

**Maneuver library (6 active + DEGRADED baseline):**

| # | Maneuver | Intent | Actuation profile |
|---|---|---|---|
| 1 | `PROMPT_STOP` | Perception lost, must stop now (sensor loss, no redundancy, not in junction) | jerk-limited decel → 0, hold lane (w=0) *(current sensor behavior)* |
| 2 | `DEFERRED_TO_SAFE_POINT` | Comms loss, ODD-permitting, perception intact | reduced-speed hold until `dist_to_safe_stop_m` reached (distance/time cap) → then PROMPT_STOP |
| 3 | `CLEAR_CONFLICT_ZONE` | Fault while in/entering a junction | controlled low speed until junction cleared (`!in_junction` + margin) → then PROMPT_STOP; speed = blind-minimal if fault=SENSOR else reduced |
| 4 | `EMERGENCY_STOP` | Last resort (ODD exit / no reachable safe point / escalation) | max decel (ignore comfort jerk cap), hold lane |
| 5 | `LIMP_TO_SAFE_EXIT` | DEGRADED (SUSPECT) + residual sensing | reduced-speed continue toward a safe exit/point, monitoring (may recover → NOMINAL or escalate → MRM) |
| 6 | `CREEP_TO_SHOULDER_EDGE` | Shoulder available; nudging to the edge is safer before stopping | low-speed creep + **bounded lateral offset (w)** toward the lane edge → then stop *(the only lateral maneuver; NOT a full pull-over path plan)* |
| — | `REDUCED_SPEED_CONTINUE` | DEGRADED baseline (no exit-seeking needed) | reduced-speed hold + monitoring |
| — | (MRC) | Minimal risk condition reached | `(0,0)` full stop, terminal |

Maneuvers 1–4 & 6 are longitudinal-centric (only 6 adds a bounded lateral offset).

---

## §3 — Decision policy (rules) + standards mapping

**Signature (pure):** `select(mode, fault_class, OddContext, EgoState, time_in_mrm) → Maneuver{id, params}`
**Arbitration model:** **priority cascade (first-match-wins, top→bottom)**, re-evaluated every tick. Priority philosophy = **position-hazard > ODD-violation > fault-class default > safety-net**.

**MRM mode — rule cascade:**

| P | Condition | → Maneuver | Standard basis / rationale |
|---|---|---|---|
| 1 | `in_junction` OR `dist_to_junction < junction_clear_margin` | **CLEAR_CONFLICT_ZONE** (blind-minimal creep if SENSOR, else reduced) | R157 MRM "avoid stopping in a hazardous position" + traffic rule — stopping in a conflict zone is worst; clear it first. Position hazard dominates. *(SENSOR → slow blind-clear = least-bad; the judgment call is documented in the matrix.)* |
| 2 | `!in_odd` (ODD exited) | **EMERGENCY_STOP** | SOTIF (outside ODD = functional insufficiency → minimize exposure) · J3016 (DDT fallback when ODD exceeded) |
| 3 | `COMMS & comms_critical` | **PROMPT_STOP** (or EMERGENCY per config) | Codex guardrail — comms safety-critical in this ODD → immediate MRM (escalation) |
| 4 | `COMMS & !critical & perception intact & safe_point valid` | **DEFERRED_TO_SAFE_POINT** (→ **CREEP_TO_SHOULDER_EDGE** if `shoulder_available` & `prefer_shoulder`) | J3016 MRM "may continue to a safe stopping location" · comms ≠ perception loss |
| 5 | `COMMS & !critical & no safe_point` | **PROMPT_STOP** | deferral impossible → controlled in-lane stop |
| 6 | `SENSOR` (any sensor loss reaching MRM = LOST) | **PROMPT_STOP** (→ CREEP_TO_SHOULDER_EDGE if `shoulder_available` & low speed & `prefer_shoulder`) | ISO 26262 E/E malfunction → reach safe state promptly · SOTIF perception insufficiency; no blind driving. *(In MRM the sensor is LOST; `sensor_redundancy` gates DEGRADED limp, not this row.)* |
| 7 | no match / safe point unreachable | **EMERGENCY_STOP** | safety-net (fail-safe default) |

**DEGRADED mode:**

| Condition | → Maneuver | Rationale |
|---|---|---|
| SUSPECT (default: no residual sensing OR no exit sought) | **REDUCED_SPEED_CONTINUE** | J3016 degraded operation · SOTIF exposure reduction |
| SUSPECT & `seek_safe_exit` & `sensor_redundancy` | **LIMP_TO_SAFE_EXIT** | residual sensing (radar+camera) assumed present → reduced-speed limp toward a safe exit + recover/escalate monitoring |

**MRC:** `(0,0)` full stop (terminal).

**MRM-commit interaction:** the FSM commits to MRM (unchanged — flapping inputs don't abort). The **maneuver evolves within MRM**: e.g., CLEAR_CONFLICT_ZONE naturally transitions to PROMPT_STOP once `!in_junction`. "MRM held" (FSM) and "maneuver transition" (policy) are separate layers.

**Artifact:** this matrix is both (a) the pure `MrmBehaviorPolicy` table-driven data (exhaustive unit tests: every condition combo → maneuver) and (b) an extension of `SAFETY_CASE.md` documenting each rule with its standard reference, rationale, priority, and non-transferability. Informed-prototype framing.

---

## §AEB — Independent collision-braking channel (defense-in-depth)

The behavior policy (§3) selects a maneuver from the *fault + static context* — it does **not** perceive dynamic obstacles. A separate, **independent** channel provides last-line collision braking so that "continue" maneuvers (CLEAR_CONFLICT_ZONE, DEFERRED_TO_SAFE_POINT, LIMP_TO_SAFE_EXIT, CREEP) can never drive into a hazard.

**Why independent:** the primary injected fault is *LiDAR loss = perception lost*. A collision channel routed through the lost sensor would be useless exactly when needed. So the AEB channel uses a **separate forward obstacle sensor** (`sensor.other.obstacle`, independent of the LiDAR) and is **not** routed through the behavior policy or the arbiter — it is a downstream reflex on the control path. This is redundancy / fault-independence, and it re-expresses the author's AEB automated-RCA background in the vehicle domain.

**Signal — the bridge publishes `/collision_risk`** (from a `sensor.other.obstacle` attached to the ego):

| Field | Meaning |
|---|---|
| `obstacle_present` (bool) | an obstacle within the detection range/cone |
| `distance_m` (float) | distance to the nearest forward obstacle |
| `ttc_s` (float) | time-to-collision = `distance / max(closing_speed, eps)` (closing = ego speed − obstacle velocity when available) |

**Reflex — pure `AebReflex`:** `override(collision_risk, planned_cmd) → cmd`:
- if `obstacle_present AND (ttc_s < ttc_threshold OR distance_m < min_dist)` → **hard brake** (`v=0`, hold `w`) → the bridge's control map yields maximum available brake.
- else → pass `planned_cmd` through unchanged.

Pure, stateless, exhaustively unit-testable (TTC/distance boundaries, pass-through, override, independence). Config `aeb.yaml`: `ttc_threshold`, `min_dist`, `detection_range`, `hit_radius`, `only_dynamics`.

**Placement — the FINAL gate:** `arbiter → /cmd_planned → aeb_guard → /cmd → bridge`. It overrides ANY planned command (it is always active on the control path), guaranteeing a hard stop when a collision is imminent regardless of the planner's intent.

**Standards framing:** an independent safety mechanism (ISO 26262 flavor — a redundant channel reducing residual risk) addressing a SOTIF triggering condition (a dynamic obstacle during a degraded maneuver), consistent with an emergency maneuver under UNECE R157. Informed prototype — a single forward obstacle, TTC-based; NOT multi-object tracking or trajectory prediction.

---

## §4 — Fail-safe, testing, evaluator, deliverables

**Fail-safe / error handling:**
- **Missing/stale context:** if `/odd_context` is absent or stale (bridge not publishing / map query failed), the policy falls back to **PROMPT_STOP** (never DEFERRED/CLEAR/CREEP, which require trustworthy context). Mirrors the "no evidence → safe side" philosophy.
- **Policy totality:** the cascade is total (P7 EMERGENCY_STOP safety-net) — no undefined case; pure, no exceptions.
- **Non-re-acceleration invariant:** within MRM, commanded speed is **monotonically non-increasing** (no maneuver transition may re-accelerate) → context flapping (e.g., junction bool jitter) cannot cause a speed-up. Plus context-transition **debounce**.
- **Selector staleness → arbiter fail-safe:** if `/mrm_maneuver` is stale during MRM, the arbiter must NOT forward nominal — it brakes by default. (Partially resolves M1 carry-forward #3: "arbiter has no `/ads_mode` staleness watchdog = fails-open.")
- **MRM-commit** invariant preserved (FSM); maneuver evolution never un-commits.

**Testing:**
- **Pure policy — exhaustive table-driven unit tests:** every `(mode × fault_class × context-predicate combo)` → expected maneuver, including priority cases (junction overrides comms-deferred), the no-context fallback, boundaries (`dist == margin`), and the non-re-acceleration invariant. (Same style as the FSM transition-matrix tests.)
- **Arbiter maneuver execution — unit tests** per profile (decel/jerk clamps, bounded creep lateral offset, reduced-speed hold). Extend existing arbiter tests.
- **AEB reflex — pure unit tests:** TTC/distance boundary (`ttc == threshold`, `dist == min_dist`), pass-through when no obstacle, hard-brake override when imminent, and independence (override holds regardless of the planned maneuver).
- **behavior_selector node** — thin (canned context → correct maneuver published) + covered by e2e.
- **CARLA e2e — representative 2–4** (extend `test_carla_e2e` patterns; CARLA-down skip preserved):
  1. **junction-clear** — fault triggered while approaching/in a junction → CLEAR_CONFLICT_ZONE selected, ego continues through (does not stop in the junction), stops just past → MRC.
  2. **deferred-to-safe-point** — comms loss on open road with a safe point ahead → DEFERRED, ego continues to the safe point, stops → MRC.
  3. *(optional)* **prompt / creep-to-shoulder** — sensor loss (no redundancy) → PROMPT_STOP, or CREEP_TO_SHOULDER_EDGE if a shoulder is available.
  4. **AEB-in-junction** — a vehicle spawned in the junction; the fault triggers CLEAR_CONFLICT_ZONE, but the obstacle sensor detects the blocker → the **AEB gate overrides with a hard stop before the conflict zone** (does NOT clear into it) → MRC. Demonstrates the independent channel preempting a continue-maneuver.
  Each e2e asserts: correct maneuver (via `/mrm_maneuver`), correct behavioral signature (stop location relative to junction/safe-point), MRC reached, CARLA async restored.

**Evaluator extensions (Python, `mrm_evaluator`):** stop-location classification (in-junction? at-safe-point? in-lane?), **junction-cleared?**, distance from fault-trigger to stop, selected maneuver(s) + transition history, lateral offset (creep). The MRM-trip verdict extends to a **maneuver-appropriateness verdict** (was the selected maneuver appropriate for the context per the matrix — justified/questionable) — a natural extension of the AEB-RCA-in-vehicle-domain thread.

**Deliverables:**
1. New `mrm_behavior` package (pure policy + selector node + `odd.yaml` + tests).
2. New `mrm_aeb` package (pure `AebReflex` + `aeb_guard` node + `aeb.yaml` + tests) — the independent collision-braking channel.
3. Modified `mrm_carla_bridge` (`/odd_context`, `sensor.other.obstacle` → `/collision_risk`, bounded lateral, arbiter output rerouted via the AEB gate), `mrm_arbiter` (maneuver execution + staleness guard, publishes `/cmd_planned`), `mrm_msgs` (`OddContext`, `MrmManeuver`, `CollisionRisk`).
4. Decision-matrix artifact (extend `SAFETY_CASE.md`) with standards mapping (incl. the independent AEB channel).
5. Evaluator metric extensions (incl. AEB activation events).
6. Exhaustive unit tests + 2–4 CARLA e2e scenarios.

## Scope boundaries / non-goals

- **No full lateral pull-over path planner.** CREEP_TO_SHOULDER_EDGE is a bounded lateral offset only; true shoulder pull-over (lateral trajectory planning) remains a future extension.
- **Residual-sensing behavior is modeled by a config assumption**, not a real redundant perception stack — LiDAR loss with redundancy is treated conservatively (PROMPT_STOP in MRM; limp only in DEGRADED).
- **Collision braking = an independent AEB-style reflex** from a single forward obstacle sensor (`sensor.other.obstacle`, a redundant channel independent of the LiDAR), always active as the final gate on the control path — but modeled minimally: one forward obstacle, TTC/distance-based; **NOT** a full perception / multi-object-tracking / trajectory-prediction stack. Always-on AEB behavior outside a fault (in NOMINAL) is exercised by the gate but not the demonstration focus.
- **Informed prototype, not a compliance artifact** — standards are cited as rationale.

## File structure (delta)

```
carla-mrm-lab/
├── config/odd.yaml                                  # NEW: ODD/policy config
├── config/aeb.yaml                                  # NEW: AEB thresholds (ttc, min_dist, sensor params)
├── docs/superpowers/specs/2026-07-24-mrm-behavior-design.md   # this spec
├── SAFETY_CASE.md                                   # EXTEND: decision matrix + AEB channel + standards
└── ros2_ws/src/
    ├── mrm_behavior/                                # NEW (C++): pure policy + selector
    │   ├── include/mrm_behavior/behavior_policy.hpp # pure MrmBehaviorPolicy + Maneuver/OddContext types
    │   ├── src/behavior_policy.cpp                  # decision matrix (table-driven)
    │   ├── src/behavior_selector_node.cpp           # thin node
    │   └── test/…                                   # exhaustive table-driven tests
    ├── mrm_aeb/                                     # NEW (C++): independent AEB channel
    │   ├── include/mrm_aeb/aeb_reflex.hpp           # pure AebReflex (collision_risk + planned_cmd -> cmd)
    │   ├── src/aeb_guard_node.cpp                   # thin final-gate node (/cmd_planned -> /cmd)
    │   └── test/…                                   # boundary / override / independence tests
    ├── mrm_msgs/msg/{OddContext,MrmManeuver,CollisionRisk}.msg  # NEW messages
    ├── mrm_carla_bridge/…                           # MODIFY: /odd_context + obstacle sensor -> /collision_risk + lateral
    ├── mrm_arbiter/…                                # MODIFY: maneuver execution + staleness guard; publishes /cmd_planned
    ├── mrm_evaluator/…                              # MODIFY: behavior metrics + maneuver verdict + AEB events
    └── mrm_bringup/…                                # MODIFY: launch wires behavior_selector + aeb_guard; new e2e
```
