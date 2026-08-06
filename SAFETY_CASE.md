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
(§3). It extends `docs/superpowers/specs/2026-07-24-mrm-behavior-design.md` §3/§AEB into a
standalone, standards-annotated artifact. **Source of truth is the code** —
`mrm_behavior/src/behavior_policy.cpp` (`select_maneuver`) and `mrm_aeb/src/aeb_reflex.cpp`
(`aeb_override`) — both pure, dependency-free functions; every row below is 1:1 with a branch in
that code and an exhaustive unit test (`mrm_behavior/test/test_behavior_policy.cpp`,
`mrm_aeb/test/test_aeb_reflex.cpp`).

For the surrounding architecture (nodes, topics, the two safety-decision state machines) see
`README.md` and the design spec. This document does not repeat that context beyond what each rule
needs.

---

## 0. Terms used in the tables

| Term | Meaning |
|---|---|
| **Mode** | Output of `mode_manager`'s FSM: `NOMINAL` / `DEGRADED` / `MRM` / `MRC` / `RECOVERY` (`AdsMode.msg`). This document only concerns the **DEGRADED** and **MRM** branches — the FSM alone decides *when* a fault escalates; the policy below only decides *which maneuver*, once the FSM has said "DEGRADED" or "MRM." |
| **FaultClass** | `NONE` / `SENSOR` / `COMMS` (`AdsMode.msg`) — which channel is faulted. |
| **OddContext** | Per-tick geometry from the CARLA map API, published on `/odd_context` (`in_junction`, `dist_to_junction_m`, `dist_to_safe_stop_m`, `shoulder_available`, …). |
| **Policy config** | Static, non-geometric flags loaded from `config/odd.yaml` at selector startup (`comms_critical`, `prefer_shoulder`, `seek_safe_exit`, `sensor_redundancy`, `junction_clear_margin_m`, ODD speed bounds, context timeout). |
| **`context_valid`** | `false` when `/odd_context` is stale or was never received (`odd_context_timeout_sec`, default 1.0 s) — the selector's own no-evidence guard, resolved *before* the cascade below runs. |

---

## 1. MRM-mode decision cascade

**Signature:** `select_maneuver(mode, fault_class, BehaviorContext, BehaviorCfg) → Maneuver`
**Arbitration model:** priority cascade, **first-match-wins, evaluated top-to-bottom, every tick.**
Priority philosophy: **position-hazard > ODD-violation > fault-class default > safety-net.**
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
| **7** | no row above matched | **EMERGENCY_STOP** | Safety-net / fail-safe default — the cascade is total (Rule P7 + P0 together guarantee no undefined case reaches the arbiter). |

**Implementation notes (kept honest against the code, not just the narrative spec):**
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

### 3.2 Signal — `/collision_risk` (`CollisionRisk.msg`)

| Field | Meaning |
|---|---|
| `obstacle_present` (bool) | an obstacle detected within the sensor's cone/range |
| `distance_m` (float) | distance to the nearest forward obstacle |
| `ttc_s` (float) | time-to-collision = distance / max(closing speed, ε) |

Sensor tuning — `detection_range=30 m`, `hit_radius=0.5 m`, `only_dynamics=true` (trips on moving
actors only, not static geometry). The detection range is sized with margin above
`odd_max_speed_mps (12.0) × ttc_threshold (1.5 s) = 18 m` so the TTC trigger, not the sensor's own
horizon, is the limiting factor. These values are the authoritative `declare_parameter` defaults in
`mrm_carla_bridge/bridge_node.py`; `config/aeb.yaml`'s `mrm_carla_bridge` section mirrors them for
documentation but is **not currently loaded by any pipeline** (the bridge is launched params-less), so
retuning means editing the declared defaults, not the YAML.

### 3.3 Reflex — pure `aeb_override(collision_risk, planned_cmd, cfg) → cmd`

```
if obstacle_present AND (ttc_s < ttc_threshold OR distance_m < min_dist):
    return Cmd{v=0, w=planned.w}     # hard brake, hold steer
else:
    return planned                  # pass through unchanged
```

Configured thresholds (`config/aeb.yaml`): `ttc_threshold=1.5 s`, `min_dist=3.0 m` — both strict
inequalities (`ttc_s == 1.5` does **not** trigger; boundary tested explicitly:
`TtcAtThresholdPassesThrough`). Pure, stateless, zero coupling to the behavior policy or the
(possibly lost) LiDAR channel; exhaustively unit-tested (TTC boundary, distance boundary, no-obstacle
pass-through, hard-brake override, and independence — an override holds regardless of what the
planner commanded, including a nominal 99 m/s "planned" input in the independence test).

### 3.4 Placement — the final gate

```
behavior_selector → /mrm_maneuver → arbiter → /cmd_planned → aeb_guard → /cmd → carla_bridge
                                                                  ▲
                                              /collision_risk ────┘  (separate obstacle sensor)
```

`aeb_guard` is the last node on the control path before the bridge. It overrides **any** planned
command — regardless of maneuver, mode, or fault class — guaranteeing a hard stop when a collision is
imminent independent of what the upstream planner intended.

### 3.5 Standards framing

An independent safety mechanism in the **ISO 26262** sense (a redundant channel reducing residual
risk from a single point of failure), addressing a **SOTIF** triggering condition (a dynamic obstacle
appearing during a degraded "continue" maneuver), and — when it intervenes — its hard-brake output is
itself consistent with an emergency maneuver under **UNECE R157**.

### 3.6 Scope limitation

Single forward obstacle, TTC/distance-based. **Not** multi-object tracking, not trajectory
prediction, not a sensor-fusion perception stack. Always-on AEB behavior outside a fault (in
`NOMINAL`) is exercised by the gate mechanically but is not this project's demonstration focus.

---

## 4. Supporting fail-safe properties (cross-reference)

These are not separate decision rows but properties that make the two cascades above trustworthy as
a *total* function — summarized here because P0/P7 above depend on them; full detail in the design
spec §4.

- **Totality:** the MRM cascade always terminates in a defined maneuver (P0 or P7 catch every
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
- `ros2_ws/src/mrm_behavior/`, `ros2_ws/src/mrm_aeb/` — implementation and exhaustive unit tests this
  document is kept in sync with.
