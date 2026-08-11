# Safety Case — MRM Behavior Layer

> [!IMPORTANT]
> **Disclaimer.** This document is an **informed-prototype design rationale**, not a certification
> artifact. `carla-mrm-lab` is a portfolio simulation; it carries no ASIL rating, has not been through
> any regulatory or functional-safety assessment process, and its CARLA results are not evidence of
> real-vehicle safety. Standards (UNECE R157, SAE J3016, ISO 21448 SOTIF, ISO 26262) are cited here as
> **design rationale** for why a rule exists — never as a claim of conformance to those standards'
> processes, verification regimes, or certification requirements.

**Scope of this document:** the decision policy that selects a Minimal-Risk Maneuver (MRM) once a
fault has been detected (§1–§2), and the independent collision-braking channel that backstops it
(§3, now classification- and direction-aware — §3.2). §6 extends the fault axis into a full
**system-level fault taxonomy** (implemented + enumerated-placeholder `FaultClass` values); §7 is a
consolidated **cause×maneuver matrix** spanning both decision layers. This document extends
`docs/superpowers/specs/2026-07-24-mrm-behavior-design.md` §3/§AEB and
`docs/superpowers/specs/2026-08-07-obstacle-classification-taxonomy-design.md` into a standalone,
standards-annotated artifact. **Source of truth is the code** —
`mrm_behavior/src/behavior_policy.cpp` (`select_maneuver`) and `mrm_aeb/src/aeb_reflex.cpp`
(`aeb_override`) — both pure, dependency-free functions — plus `mrm_msgs/msg/AdsMode.msg` and
`mrm_msgs/msg/CollisionRisk.msg` for the taxonomy constants and
`mrm_carla_bridge/mrm_carla_bridge/bridge_node.py` for the obstacle-classification and
closing-speed-projection rules that feed `CollisionRisk`; every row below is 1:1 with a branch in
that code and an exhaustive unit test (`mrm_behavior/test/test_behavior_policy.cpp`,
`mrm_aeb/test/test_aeb_reflex.cpp`).

For the surrounding architecture (nodes, topics, the two safety-decision state machines) see
`README.md` and the design specs. This document does not repeat that context beyond what each rule
needs.

---

## 0. Terms used in the tables

| Term | Meaning |
|---|---|
| **Mode** | Output of `mode_manager`'s FSM: `NOMINAL` / `DEGRADED` / `MRM` / `MRC` / `RECOVERY` (`AdsMode.msg`). This document only concerns the **DEGRADED** and **MRM** branches — the FSM alone decides *when* a fault escalates; the policy below only decides *which maneuver*, once the FSM has said "DEGRADED" or "MRM." |
| **FaultClass** | The fault-cause axis (`AdsMode.msg` `FC_*` constants, source of truth). Three values are **implemented** today — `NONE` / `SENSOR` / `COMMS` — the other six are **enumerated placeholders** (`LOCALIZATION_LOSS`, `PLANNING_FAILURE`, `CONTROL_ACTUATOR_FAULT`, `COMPUTE_POWER_FAULT`, `MAP_MISMATCH`, `PREDICTION_FAILURE`); see §6 for the full taxonomy + standards rationale. Duplicated across two C++ enums (`mrm_behavior/include/mrm_behavior/behavior_policy.hpp`, `mrm_mode_manager/include/mrm_mode_manager/mode_manager_fsm.hpp`), both locked to the message constants with `static_assert`. |
| **OddContext** | Per-tick geometry from the CARLA map API, published on `/odd_context` (`in_junction`, `dist_to_junction_m`, `dist_to_safe_stop_m`, `shoulder_available`, …). |
| **Policy config** | Static, non-geometric flags loaded from `config/odd.yaml` at selector startup (`comms_critical`, `prefer_shoulder`, `seek_safe_exit`, `sensor_redundancy`, `junction_clear_margin_m`, ODD speed bounds, context timeout). |
| **`context_valid`** | `false` when `/odd_context` is stale or was never received (`odd_context_timeout_sec`, default 1.0 s) — the selector's own no-evidence guard, resolved *before* the cascade below runs. |

---

## 1. MRM-mode decision cascade

**Signature:** `select_maneuver(mode, fault_class, BehaviorContext, BehaviorCfg) → Maneuver`
**Arbitration model:** priority cascade, **first-match-wins, evaluated top-to-bottom, every tick.**
Priority philosophy: **position-hazard > ODD-violation > fault-class default > safety-net.** The
"fault-class default" tier (P3–P8) now spans both the three **implemented** `FaultClass` values
(`SENSOR`, `COMMS`) and the six **enumerated-placeholder** system-level values (§6) — position-hazard
and ODD-violation still dominate every fault class, implemented or placeholder alike, by construction
of the cascade (P0–P2 are evaluated first, unconditionally).
Because it is re-evaluated every tick (not latched), the selected maneuver naturally transitions as
the ego's geometry changes — e.g. `CLEAR_CONFLICT_ZONE` → `PROMPT_STOP` once the junction is cleared
— without the FSM's MRM-commit being touched. "MRM held" (FSM) and "maneuver transition" (this
policy) are independent layers.

| P | Condition | → Maneuver | Standard basis / rationale |
|---|---|---|---|
| **0** | `!context_valid` (`/odd_context` absent or stale > 1.0 s) | **PROMPT_STOP** | No-evidence-fallback: geometry-dependent maneuvers (DEFERRED / CLEAR / CREEP) require a trustworthy context; without it, only the context-independent in-lane stop is safe. Evaluated *before* the cascade proper — takes precedence over every other row. |
| **1** | `in_junction` **OR** `dist_to_junction_m < junction_clear_margin_m` (8.0 m; strict `<` — `dist == margin` does **not** trip this row) | **CLEAR_CONFLICT_ZONE** (blind-minimal creep if `fault=SENSOR`, else reduced speed) | **UNECE R157** MRM principle "avoid stopping in a hazardous position," reinforced by ordinary traffic rules — stopping dead inside an intersection is worse than clearing it. Position-hazard dominates every other consideration, including a pending comms-deferred stop (P1 beats P4 by construction of the cascade). *Judgment call, documented, not hidden: under `SENSOR` fault the vehicle is blind while clearing — a "least-bad" tradeoff, not a claim that blind creep is risk-free.* |
| **2** | `!in_odd` (outside the configured ODD speed/road-type envelope: 0–12 m/s / ~43 km/h) | **EMERGENCY_STOP** | **ISO 21448 SOTIF** — operating outside the declared ODD is a functional insufficiency; minimize exposure immediately. **SAE J3016** — DDT fallback triggers when ODD limits are exceeded. |
| **3** | `fault=COMMS` **AND** `comms_critical` (site/fleet policy flag) | **PROMPT_STOP** | Local safety-policy escalation: this ODD treats comms loss as safety-critical (e.g. remote-supervision-dependent zone) → immediate stop rather than deferral, even though perception is intact. |
| **4** | `fault=COMMS` **AND** `!comms_critical` **AND** `dist_to_safe_stop_m ≥ 0` (a reachable safe-stop point exists) | **DEFERRED_TO_SAFE_POINT** (→ **CREEP_TO_SHOULDER_EDGE** if `shoulder_available` and `prefer_shoulder`) | **SAE J3016** MRM: "may continue to a suitable stopping location" when the DDT can still be performed — comms loss is not a perception loss, so continuing under reduced speed to a planned point is legitimate. |
| **5** | `fault=COMMS` **AND** `!comms_critical` **AND** no reachable safe point (`dist_to_safe_stop_m < 0`) | **PROMPT_STOP** | Deferral is infeasible without a target point — fall back to a controlled in-lane stop rather than continuing indefinitely. |
| **6** | `fault=SENSOR` (any sensor loss that reached MRM, i.e. `Health=LOST`) | **PROMPT_STOP** (→ **CREEP_TO_SHOULDER_EDGE** if `shoulder_available` and `prefer_shoulder`) | **ISO 26262** E/E malfunction handling — reach a safe state promptly on a detected fault. **ISO 21448 SOTIF** — perception insufficiency: no continued "blind" driving on a lost sensor. `sensor_redundancy` does **not** gate this row — that flag only relaxes behavior in **DEGRADED** (§2); once the fault has escalated to MRM the sensor is treated as fully lost. |
| **7** | *(placeholder — enumerated; detection/injection deferred)* `fault ∈ {CONTROL_ACTUATOR_FAULT, COMPUTE_POWER_FAULT}` | **EMERGENCY_STOP** | **ISO 26262** — a fault in the actuation path or the compute/power supply itself is the E/E-malfunction case the standard's "safe state" requirement is written for: the system's ability to execute *any* controlled maneuver (including a gentler `PROMPT_STOP`) is itself in question, so the response cannot rely on continued fine control. **SAE J3016** — this is the DDT-fallback case with the least remaining trust in the ADS's authority. Never produced at runtime today (§6). |
| **8** | *(placeholder — enumerated; detection/injection deferred)* `fault ∈ {LOCALIZATION_LOSS, PLANNING_FAILURE, MAP_MISMATCH, PREDICTION_FAILURE}` | **PROMPT_STOP** | **SAE J3016** DDT fallback — perception/cognition-layer insufficiencies (lost pose confidence, no feasible plan, a stale/mismatched map, unreliable prediction of other traffic) where actuation itself remains trustworthy, so a controlled in-lane stop — not the hardest stop — is the appropriate fallback. **ISO 21448 SOTIF** — each is a distinct triggering-condition/functional-insufficiency class (§6); the taxonomy keeps them separate for future detection work even though they share one maneuver today. Never produced at runtime today (§6). |
| **9** | no row above matched | **EMERGENCY_STOP** | Safety-net / fail-safe default — the cascade is total (Rule P9 + P0 together guarantee no undefined case reaches the arbiter). In practice only `fault=NONE` reaching `MRM` falls through to this row, since every other `FaultClass` value is handled by P3–P8. |

**Implementation notes (kept honest against the code, not just the narrative spec):**
- Rows **P7–P8** are the six system-level `FaultClass` placeholders (§6): implemented as real branches
  in `select_maneuver` and exhaustively unit-tested (`test_behavior_policy.cpp`:
  `LocalizationLossPromptStop`, `PlanningFailurePromptStop`, `ControlActuatorFaultEmergency`,
  `ComputePowerFaultEmergency`, `MapMismatchPromptStop`, `PredictionFailurePromptStop`), but
  **enumerated only** — no FSM/monitor code currently detects or injects these fault classes (spec
  Q1=A), so P7–P8 are never reached at runtime; they are exercised by unit test only.
- Row P6's shoulder-creep branch is gated on `shoulder_available && prefer_shoulder` only; the design
  spec's parenthetical "at low speed" is not a separate condition in `select_maneuver` — low speed is
  a property of `CREEP_TO_SHOULDER_EDGE`'s own actuation profile (`creep_speed` in the arbiter), not an
  extra selection guard. Documented here rather than silently dropped.
- Boundary is deliberately tested at both sides: `dist_to_junction_m == 8.0` → **does not** trigger P1
  (`JunctionBoundaryAtMarginDoesNotClear`); `5.0` does (`ApproachingJunctionWithinMarginClears`).

---

## 2. DEGRADED-mode decision

`DEGRADED` is not yet an MRM commitment — it is the FSM's "suspect" state, entered before a fault is
confirmed lost. The policy here is deliberately more permissive than the MRM cascade above.

| P | Condition | → Maneuver | Rationale |
|---|---|---|---|
| **1** | `sensor_redundancy` **AND** `seek_safe_exit` **AND** `dist_to_safe_stop_m ≥ 0` | **LIMP_TO_SAFE_EXIT** | **SAE J3016** degraded-operation continuation · **ISO 21448 SOTIF** exposure reduction via limiting exposure time rather than exposure severity — permitted *only* when residual sensing is assumed present (config: radar+camera) **and** an exit point is actually reachable; monitors for recovery → `NOMINAL` or escalation → `MRM`. |
| **2** (default) | otherwise — no residual sensing, or exit not sought, or no reachable exit | **REDUCED_SPEED_CONTINUE** | **SAE J3016** degraded operation · **SOTIF** exposure reduction via speed. The conservative default: absent an explicit config assertion of residual sensing *and* a real reachable exit, slow in place rather than limp. |

**Implementation note:** the narrative spec's DEGRADED table doesn't list "reachable exit" as a
gating condition for `LIMP_TO_SAFE_EXIT` — the code (`behavior_policy.cpp`) does require
`dist_to_safe_stop_m ≥ 0.0f` in addition to `sensor_redundancy` and `seek_safe_exit`. Documented here
as implemented (`DegradedRedundancyWithoutSafePointReducedSpeed` test): assumed residual sensing
without an actual destination is not sufficient to justify limping.

**Actuation limitation (prototype).** The two DEGRADED maneuvers above
(`REDUCED_SPEED_CONTINUE`, `LIMP_TO_SAFE_EXIT`) are *computed* by the behavior layer and *arbitrated*
onto `/cmd`, but the CARLA bridge overrides the vehicle only in `MRM`/`MRC` (`_OVERRIDE_MODES` in
`mrm_carla_bridge/bridge_node.py`): in `DEGRADED` the Traffic-Manager autopilot keeps driving and
`/cmd` is ignored, so these reduced-speed maneuvers are **advisory-only** in this simulation. This is
a deliberate scope boundary (DEGRADED is the pre-commit suspect state, and the e2e exercises only the
MRM path), not a safety claim — extending actuation into DEGRADED is future work.

**MRC (minimal risk condition):** `(v=0, w=0)`, terminal — full stop, no further maneuver evaluation.

---

## 3. §AEB — Independent collision-braking channel (defense-in-depth)

The decision policy above (§1–§2) selects a maneuver from **fault + static context only** — it has
no notion of a dynamic obstacle. Several of its maneuvers *continue moving*
(`CLEAR_CONFLICT_ZONE`, `DEFERRED_TO_SAFE_POINT`, `LIMP_TO_SAFE_EXIT`, `CREEP_TO_SHOULDER_EDGE`).
A separate, **independent** channel exists so that none of those "continue" maneuvers can drive into
a hazard.

### 3.1 Why independent

The project's primary injected fault is **LiDAR loss** ("sensor lost" = perception lost). A collision
channel that itself depended on the LiDAR would be exactly unavailable when most needed. The AEB
channel therefore:

- reads from a **separate obstacle sensor** — `sensor.other.obstacle`, attached independently of the
  LiDAR, published as `/collision_risk` by the bridge;
- is **not routed through the behavior policy or the arbiter** — it sits downstream of both, as the
  final element on the control path;
- is **always active**, in every mode, not only during MRM — it does not need to know a maneuver was
  selected to intervene.

This is the redundancy / fault-independence argument in ISO 26262 terms: two channels (planned
behavior, collision reflex) that do not share a failure mode (lost LiDAR) both have to fail for the
vehicle to drive into a detected obstacle.

### 3.2 Obstacle-cause taxonomy (idealized classification oracle)

The reflex does not just brake on *any* object in range — it **classifies** the obstacle and gates on
its **approach direction**, so it is no more conservative than each class needs, and it never
over-brakes a receding or crossing actor (the PR #4 review finding this milestone addresses).

| Class (`CollisionRisk` constant) | Classification rule (`mrm_carla_bridge`) | Conservatism (`ttc_threshold` / `min_dist`) |
|---|---|---|
| `CLASS_UNKNOWN` = 0 | no resolvable actor, or an unreadable `type_id` (actor destroyed between detection and publish) | 2.5 s / 6.0 m — 2nd-most conservative: the fail-safe default for "don't know what this is" |
| `CLASS_VEHICLE` = 1 | `type_id` starts with `vehicle.` | 1.5 s / 3.0 m — baseline |
| `CLASS_VRU` = 2 | `type_id` starts with `walker.` | 3.0 s / 8.0 m — **most conservative of any class** (brakes earliest) |
| `CLASS_STATIC` = 3 | any other resolvable actor (props, static meshes — non-vehicle, non-walker) | 1.5 s / 3.0 m — baseline, same as `VEHICLE` |

**Conservatism ordering:** `VRU` > `UNKNOWN` > `VEHICLE` = `STATIC` (larger threshold ⇒ brakes
earlier/farther). `UNKNOWN` ≥ `VEHICLE` is the specific invariant that is exhaustively unit-tested
(`UnknownAtLeastAsConservativeAsVehicle`) — an unclassified obstacle must never be treated *more*
leniently than a known vehicle, and a vulnerable road user gets the largest margin of any class.

**Approaching-only gate.** A single, class-independent gate is checked *before* any per-class
threshold: `closing_speed_mps > 0` (the obstacle velocity relative to ego, projected onto the ego's
forward axis by the bridge — §3.3). A receding or purely lateral-crossing obstacle never trips the
AEB, regardless of class, distance, or TTC value. Exhaustively unit-tested: `RecedingDoesNotBrake`
(closing ≤ 0 never brakes even when close), `DistanceGateApproachingOnly` (distance below `min_dist`
alone is insufficient without also approaching).

**Idealized-oracle disclaimer.** `obstacle_class` and `closing_speed_mps` are derived from **CARLA
ground truth** — the hit actor's `type_id` string and its true velocity vector, read directly by
`mrm_carla_bridge` — not by any perception or classification model. No camera, LiDAR segmentation, or
object tracker is involved. This is an **idealized classification oracle** standing in for a
perception stack, consistent with this project's stated non-goal of not building a real perception
pipeline (vision/segmentation classification is commodity work that would dilute this portfolio's
safety/behavior focus and add GPU contention). No claim is made that a fielded ADS's object classifier
would be this accurate or this immediate; a real perception channel, if ever wanted, is a separate
repo.

**Rationale note (real-fleet experience, no NDA specifics).** The approaching-only gate is informed by
field experience with fielded delivery-robot fleets: over-braking on receding or laterally-crossing
actors is a common false-positive pattern in production obstacle-avoidance/AEB systems, and root-cause
work on such false positives generally traces to exactly this missing direction-awareness — not a lack
of raw detection. That experience is cited here as **design rationale only** (why this gate exists),
not as a specific incident, dataset, fleet, or vendor detail.

### 3.3 Signal — `/collision_risk` (`CollisionRisk.msg`)

| Field | Meaning |
|---|---|
| `obstacle_present` (bool) | an obstacle detected within the sensor's cone/range |
| `distance_m` (float) | distance to the nearest forward obstacle |
| `ttc_s` (float) | time-to-collision = distance / max(closing speed, ε), where closing speed is the **projected** (ego-forward-axis) component below — `ttc_s` is a large sentinel, not a negative/undefined value, whenever the obstacle is not actually closing |
| `closing_speed_mps` (float) | **projected closing speed** — `(v_ego − v_obstacle) · forward_unit`; `> 0` = approaching, `≤ 0` = receding/crossing (§3.2) — the value the reflex's approaching gate reads directly |
| `obstacle_class` (uint8) | `CLASS_UNKNOWN=0` / `CLASS_VEHICLE=1` / `CLASS_VRU=2` / `CLASS_STATIC=3` (§3.2) — indexes the reflex's per-class threshold arrays |

Sensor tuning — `detection_range=30 m`, `hit_radius=0.5 m`, `only_dynamics=true` (trips on moving
actors only, not static geometry). The detection range is sized with margin above
`odd_max_speed_mps (12.0) × ttc_threshold (1.5 s) = 18 m` so the TTC trigger, not the sensor's own
horizon, is the limiting factor — **for the baseline (`VEHICLE`/`STATIC`) `ttc_threshold=1.5 s` this
sizing was originally computed against.** The §3.2 per-class extension raised `ttc_threshold_vru` to
3.0 s without re-deriving this margin: `12.0 × 3.0 = 36 m > 30 m`, so for the `VRU` class the sensor's
own 30 m detection horizon — not its TTC threshold — is now the binding constraint (a VRU closing at
the ODD speed ceiling is first detected only at 30 m, where `ttc_s = 30/12 = 2.5 s`, already below the
3.0 s `VRU` threshold). **Documented as a known gap, not fixed here** — correctness is unaffected (the
`VRU` threshold still fires, just range-constrained rather than TTC-constrained), and re-deriving
sensor sizing per class falls under this project's already-declared, deferred parameter-tuning/sweep
non-goal (same class of gap as the previously-noted `min_dist` finding). These values are the
authoritative `declare_parameter` defaults in `mrm_carla_bridge/bridge_node.py`; `config/aeb.yaml`'s
`mrm_carla_bridge` section mirrors them for documentation but is **not currently loaded by any
pipeline** (the bridge is launched params-less), so retuning means editing the declared defaults, not
the YAML.

### 3.4 Reflex — pure `aeb_override(collision_risk, planned_cmd, cfg) → cmd`

```
c = clamp(obstacle_class, [0..3], else 0)        # defensive clamp; cfg arrays are indexed 0..3
approaching = closing_speed_mps > 0              # §3.2 gate — checked before any class threshold
if obstacle_present AND approaching AND
   (ttc_s < ttc_threshold[c] OR distance_m < min_dist[c]):
    return Cmd{v=0, w=planned.w}     # hard brake, hold steer
else:
    return planned                  # pass through unchanged (incl. whenever not approaching)
```

Configured **per-class** thresholds (`config/aeb.yaml`, indexed by `CollisionRisk::obstacle_class`,
locked with `static_assert` in `aeb_guard_node.cpp` so the array index always matches the message
constant):

| Class | `ttc_threshold` (s) | `min_dist` (m) |
|---|---|---|
| `UNKNOWN` (0) | 2.5 | 6.0 |
| `VEHICLE` (1) | 1.5 | 3.0 |
| `VRU` (2) | 3.0 | 8.0 |
| `STATIC` (3) | 1.5 | 3.0 |

Both strict inequalities per class (`ttc_s == ttc_threshold[c]` does **not** trigger; boundary tested
per class: `TtcAtThresholdPasses`). Pure, stateless, zero coupling to the behavior policy or the
(possibly lost) LiDAR channel; exhaustively unit-tested — per-class TTC/distance boundaries,
approaching vs. receding (`RecedingDoesNotBrake`), the approaching-only distance gate
(`DistanceGateApproachingOnly`), cross-class comparison (`VruBrakesEarlierThanVehicle`,
`UnknownAtLeastAsConservativeAsVehicle`), no-obstacle pass-through, hard-brake override, and
independence (`IndependenceOverridesAnyPlanned` — an override holds regardless of what the planner
commanded, including a nominal high-speed "planned" input).

### 3.5 Placement — the final gate

```
behavior_selector → /mrm_maneuver → arbiter → /cmd_planned → aeb_guard → /cmd → carla_bridge
                                                                  ▲
                                              /collision_risk ────┘  (separate obstacle sensor)
```

`aeb_guard` is the last node on the control path before the bridge. It overrides **any** planned
command — regardless of maneuver, mode, or fault class — guaranteeing a hard stop when a collision is
imminent independent of what the upstream planner intended.

### 3.6 Standards framing

An independent safety mechanism in the **ISO 26262** sense (a redundant channel reducing residual
risk from a single point of failure), addressing a **SOTIF** triggering condition (a dynamic obstacle
appearing during a degraded "continue" maneuver), and — when it intervenes — its hard-brake output is
itself consistent with an emergency maneuver under **UNECE R157**. The §3.2 per-class conservatism
ordering (`VRU` most conservative; `UNKNOWN` at least as conservative as `VEHICLE`) is a
vulnerable-road-user-protection **engineering judgment**, not a specific cited clause of any one
standard above — it is applied in the same spirit the rest of this channel already follows: minimize
risk exposure and err conservative under classification uncertainty.

### 3.7 Scope limitation

Single forward obstacle, TTC/distance-based. **Not** multi-object tracking, not trajectory
prediction, not a sensor-fusion perception stack. Always-on AEB behavior outside a fault (in
`NOMINAL`) is exercised by the gate mechanically but is not this project's demonstration focus.
The §3.2 obstacle-cause taxonomy is an **idealized classification oracle** (CARLA `type_id` + true
velocity) — not a vision/LiDAR perception model — and does **not** classify interaction type: cut-in,
following, and lateral-crossing are all reduced to the same scalar projected closing speed, with no
trajectory or intent estimate behind it.

---

## 4. Supporting fail-safe properties (cross-reference)

These are not separate decision rows but properties that make the two cascades above trustworthy as
a *total* function — summarized here because P0/P9 above depend on them; full detail in the design
spec §4.

- **Totality:** the MRM cascade always terminates in a defined maneuver (P0 or P9 catch every
  otherwise-unmatched case) — `select_maneuver` has no undefined branch and throws no exception.
- **Non-re-acceleration invariant:** within MRM, the arbiter enforces commanded `v = min(profile_target,
  v_current)` for every non-`NONE` maneuver — a maneuver transition (e.g. context flapping on a
  junction boundary) can never command a speed increase.
- **Selector staleness → arbiter fail-safe:** if `/mrm_maneuver` goes stale (default timeout 0.5 s)
  while the mode is non-nominal, the arbiter brakes rather than forwarding a stale/nominal command —
  it does not fail open.
- **MRM-commit is untouched:** all of the above operates *within* a mode the FSM has already
  committed to; maneuver evolution (§1) never un-commits an MRM the FSM has entered.

---

## 5. Non-transferability note

This project's engineering background is **low-speed delivery/service robots**, where the correct
minimal-risk maneuver on a fault is almost always simply "stop in place." That intuition **does not
transfer directly** to road vehicles, and this decision matrix exists specifically because it doesn't:

- **Stopping distance and following-traffic risk scale with speed, not with the fault.** A delivery
  robot at ~1 m/s stops in centimeters; nothing meaningfully "closes in" on it. A road vehicle
  decelerating abruptly, even within this project's modest ODD ceiling (12 m/s / ~43 km/h, far below
  highway speed), creates a **rear-end collision risk from following traffic** that has no equivalent
  in the robot case — this is a large part of *why* UNECE R157 frames MRM as "avoid stopping in a
  hazardous position" rather than "stop as fast as possible," and why row P1 above exists at all
  (clear the junction before stopping) where a robot's decision matrix would simply have "stop."
- **Position hazard, not just fault severity, determines the maneuver.** A robot's "just stop" logic
  is fault-driven (what broke?); this matrix is additionally *position*-driven (where are you when it
  broke?) — the same `SENSOR` fault yields `CLEAR_CONFLICT_ZONE` in a junction (P1) but `PROMPT_STOP`
  on open road (P6), because the hazard of the *position* dominates the hazard of the *fault*. That
  distinction is largely absent from a low-speed robot's fallback logic, where nearly every position
  is equally low-consequence to stop in.
- **What this prototype does *not* model:** it does not simulate following-vehicle braking response,
  human reaction time, or an actual stopping-distance/following-distance calculation — the "rear-end
  risk" argument above is the **design rationale** cited from the standards (why the rule exists), not
  a measured or simulated quantity in this codebase. No claim is made that any specific maneuver here
  is quantitatively safer at a given speed; the claim is only that the matrix's *shape* — position
  before fault, continue-then-stop as a first-class option — correctly reflects a road-vehicle concern
  a robot's fallback logic does not need to have.

---

## 6. System-level fault taxonomy (extended `FaultClass`)

**Scope (Q1=A, brainstorming decision — design spec §1):** this milestone fully implements the
*obstacle*/AEB axis (§3) but treats the *system-level* fault axis as an **enumerated placeholder
scaffold** — the taxonomy, the C++ enum values, and each value's default maneuver (§1 rows P7–P8) are
implemented and unit-tested; **detection and injection are deferred to a future milestone.** None of
the six placeholder values below is ever produced by any FSM, monitor, or fault-injection code in this
repository today — they exist only as typed enum values a future detector could populate.

`FaultClass` is the single fault-cause axis behind both decision layers in this document. Its
authoritative representation is `mrm_msgs/msg/AdsMode.msg`'s `FC_*` constants; it is duplicated
(`select_maneuver` and the FSM's `update` are both pure, dependency-free functions that must not
`#include` a ROS message header) into two identical C++ enums,
`mrm_behavior/include/mrm_behavior/behavior_policy.hpp` and
`mrm_mode_manager/include/mrm_mode_manager/mode_manager_fsm.hpp`, each locked to the message constants
by a block of `static_assert`s (`behavior_selector_node.cpp`, `mode_manager_node.cpp`) — a value drift
between either enum and the message is a compile error, not a runtime surprise.

| # | `FaultClass` | Status | Meaning | Standard basis / rationale | §1 row → maneuver |
|---|---|---|---|---|---|
| 0 | `NONE` | implemented | no fault active | — (baseline / nominal reference value) | — (never reaches the MRM cascade with a real row) |
| 1 | `SENSOR` | **implemented** | a perception sensor's health has reached `LOST` | **ISO 21448 SOTIF** — perception insufficiency. **ISO 26262** — a detected E/E fault must reach a safe state promptly. | P6 → `PROMPT_STOP` / `CREEP_TO_SHOULDER_EDGE` |
| 2 | `COMMS` | **implemented** | loss of the remote-supervision / communication link | **SAE J3016** — DDT fallback may continue to a suitable stopping location when the DDT itself (perception + control) remains unaffected by a comms loss. | P3–P5 → `PROMPT_STOP` / `DEFERRED_TO_SAFE_POINT` / `CREEP_TO_SHOULDER_EDGE` |
| 3 | `LOCALIZATION_LOSS` | *placeholder* | pose-estimate confidence has degraded below a usable threshold (e.g. GNSS / map-matching divergence) | **SAE J3016** DDT fallback — the ADS can no longer safely perform the DDT without a trusted pose. **ISO 21448 SOTIF** — localization insufficiency is a documented triggering-condition category. | P8 → `PROMPT_STOP` |
| 4 | `PLANNING_FAILURE` | *placeholder* | the trajectory/motion planner cannot produce a valid, collision-free plan for the current scene | **SAE J3016** DDT fallback — an ADS unable to plan cannot continue performing the DDT. **ISO 21448 SOTIF** — a planning-layer functional insufficiency. | P8 → `PROMPT_STOP` |
| 5 | `CONTROL_ACTUATOR_FAULT` | *placeholder* | a fault in the low-level actuation path (steering / brake / throttle actuator or its control loop) | **ISO 26262** — an E/E malfunction in the control path itself: the system's ability to execute *any* commanded maneuver is compromised, so the response must not depend on continued fine actuator control. | P7 → `EMERGENCY_STOP` (hardest stop — least reliance on the compromised channel) |
| 6 | `COMPUTE_POWER_FAULT` | *placeholder* | a fault in the compute platform or its power supply (e.g. an ECU brownout / imminent reset) | **ISO 26262** — a hardware/power failure threatens the integrity of the *whole* compute stack, not one function; treated with the same urgency as an actuator fault since either can silently invalidate every other channel's output. | P7 → `EMERGENCY_STOP` |
| 7 | `MAP_MISMATCH` | *placeholder* | the loaded reference/HD map disagrees with the observed environment (e.g. stale lane geometry, an unmapped closure) | **ISO 21448 SOTIF** — map insufficiency is a documented SOTIF triggering-condition category. | P8 → `PROMPT_STOP` |
| 8 | `PREDICTION_FAILURE` | *placeholder* | the prediction module's confidence in other traffic participants' future motion has collapsed | **SAE J3016** — object/event detection *and response* (OEDR) includes predicting other participants; this is an OEDR insufficiency. **ISO 21448 SOTIF** — also a documented triggering-condition category. | P8 → `PROMPT_STOP` |

**Testing.** Each placeholder value has a dedicated `select_maneuver` unit test in
`mrm_behavior/test/test_behavior_policy.cpp` (`LocalizationLossPromptStop`,
`PlanningFailurePromptStop`, `ControlActuatorFaultEmergency`, `ComputePowerFaultEmergency`,
`MapMismatchPromptStop`, `PredictionFailurePromptStop`) asserting enum value → expected maneuver; this
is the *only* place these values are ever exercised. This is intentional taxonomy scaffolding for a
future milestone — not dead code, and not evidence that any detection capability exists today.
Informed-prototype framing applies here as everywhere in this document: no compliance claim is made
by enumerating these values, and no claim is made about detection feasibility or timeline.

---

## 7. Full cause × maneuver matrix

A single summary view across **both** independent decision layers this document covers — the
behavior-policy cascade (§1, mode-gated, fault-cause-indexed) and the AEB reflex (§3, always-on,
obstacle-cause-indexed). These layers are **not** merged in code — obstacle classification stays
AEB-local by design (design spec Q2=A: the AEB remains an independent reflex; obstacle information is
deliberately *not* routed into the maneuver policy, preserving the defense-in-depth argument of §3.1).
This table is a documentation-level cross-reference, not a single dispatch function — each row still
traces to exactly one of the two source-of-truth functions named in this document's header.

Position-hazard and ODD-exit rows (§1 P0–P2) are context/geometry gates, not a *cause* axis, and are
intentionally excluded here — see §1 for the complete cascade including those.

| Layer | Cause | Trigger (abbreviated — see detail) | → Response | Status | Detail |
|---|---|---|---|---|---|
| AEB reflex (always-on, every mode) | obstacle = `VEHICLE`, approaching | `ttc_s<1.5` or `dist_m<3.0` | hard brake (`v=0`, hold steer) | **implemented** | §3.2, §3.4 |
| AEB reflex | obstacle = `VRU`, approaching | `ttc_s<3.0` or `dist_m<8.0` | hard brake | **implemented** | §3.2, §3.4 |
| AEB reflex | obstacle = `STATIC`, approaching | `ttc_s<1.5` or `dist_m<3.0` | hard brake | **implemented** | §3.2, §3.4 |
| AEB reflex | obstacle = `UNKNOWN`, approaching | `ttc_s<2.5` or `dist_m<6.0` | hard brake | **implemented** | §3.2, §3.4 |
| AEB reflex | any class, **not** approaching (`closing_speed_mps ≤ 0`) | — | pass through (never brakes) | **implemented** | §3.2 |
| Behavior cascade (mode = MRM) | `FaultClass=SENSOR` | — | `PROMPT_STOP` / `CREEP_TO_SHOULDER_EDGE` | **implemented** | §1 P6 |
| Behavior cascade | `FaultClass=COMMS`, `comms_critical` | — | `PROMPT_STOP` | **implemented** | §1 P3 |
| Behavior cascade | `FaultClass=COMMS`, deferred, safe point reachable | — | `DEFERRED_TO_SAFE_POINT` / `CREEP_TO_SHOULDER_EDGE` | **implemented** | §1 P4 |
| Behavior cascade | `FaultClass=COMMS`, no safe point | — | `PROMPT_STOP` | **implemented** | §1 P5 |
| Behavior cascade | `FaultClass=CONTROL_ACTUATOR_FAULT` | — | `EMERGENCY_STOP` | **placeholder — enumerated; detection/injection deferred** | §1 P7, §6 |
| Behavior cascade | `FaultClass=COMPUTE_POWER_FAULT` | — | `EMERGENCY_STOP` | **placeholder — enumerated; detection/injection deferred** | §1 P7, §6 |
| Behavior cascade | `FaultClass=LOCALIZATION_LOSS` | — | `PROMPT_STOP` | **placeholder — enumerated; detection/injection deferred** | §1 P8, §6 |
| Behavior cascade | `FaultClass=PLANNING_FAILURE` | — | `PROMPT_STOP` | **placeholder — enumerated; detection/injection deferred** | §1 P8, §6 |
| Behavior cascade | `FaultClass=MAP_MISMATCH` | — | `PROMPT_STOP` | **placeholder — enumerated; detection/injection deferred** | §1 P8, §6 |
| Behavior cascade | `FaultClass=PREDICTION_FAILURE` | — | `PROMPT_STOP` | **placeholder — enumerated; detection/injection deferred** | §1 P8, §6 |

---

## References

- UNECE Regulation No. 157 — Automated Lane Keeping Systems (ALKS): Minimal Risk Maneuver requirements.
- SAE J3016 — Taxonomy and Definitions for Terms Related to Driving Automation Systems (DDT fallback,
  minimal risk condition).
- ISO 21448 — Safety of the Intended Functionality (SOTIF): functional insufficiency, triggering
  conditions, exposure.
- ISO 26262 — Road vehicles — Functional Safety: safe state, E/E systems, redundant/independent
  safety mechanisms.
- `docs/superpowers/specs/2026-07-24-mrm-behavior-design.md` — full design spec (§1 architecture,
  §2 ODD/maneuver library, §3 decision policy, §4 fail-safe/testing/evaluator).
- `docs/superpowers/specs/2026-08-07-obstacle-classification-taxonomy-design.md` — design spec for
  the obstacle-cause taxonomy (§3.2) and the system-level fault taxonomy (§6), including the
  scope/non-goal decisions (Q1–Q4) this document's §6–§7 implement.
- `ros2_ws/src/mrm_behavior/`, `ros2_ws/src/mrm_aeb/` — implementation and exhaustive unit tests this
  document is kept in sync with.
- `ros2_ws/src/mrm_msgs/msg/CollisionRisk.msg`, `ros2_ws/src/mrm_msgs/msg/AdsMode.msg` — the
  authoritative `obstacle_class` / `FaultClass` constants (§3.2, §6).
- `ros2_ws/src/mrm_carla_bridge/mrm_carla_bridge/bridge_node.py` — the `type_id`→class classification
  and projected-closing-speed computation that populates `/collision_risk` (§3.2, §3.3).
