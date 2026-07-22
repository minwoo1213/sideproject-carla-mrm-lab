# carla-mrm-lab — Design Spec

**Date:** 2026-07-22
**Status:** Draft for review
**One-liner:** When a road vehicle loses a safety-relevant input (LiDAR signal, or the comms/remote-operator link) mid-drive, this system detects the loss and executes a Minimal Risk Maneuver (MRM) to reach a Minimal Risk Condition (MRC) — with the whole event measured and judged quantitatively. Built on CARLA + ROS2.

> **Disclaimer (must appear verbatim in README):** This is an **ISO 26262 / ISO 21448 (SOTIF)-informed prototype**, not a certified or ASIL-rated safety implementation. Simulator results are **not** evidence of real-vehicle safety.

---

## 1. Context & Goals

This is a portfolio side project for an engineer moving from **outdoor/indoor autonomous robots** into **automotive autonomous driving**. It is deliberately designed to do three things at once:

1. **Fill the vehicle-domain gap** — use CARLA, the industry-standard car AD simulator, and vehicle-domain safety framing (ISO 26262 / SOTIF, stopping distance, jerk, lane-keeping).
2. **Fill the Planning/algorithm-implementation gap** — the fault-injection, monitoring, mode-management, and arbitration logic is written from scratch (no drop-in library exists for this on CARLA), so it is genuinely the author's own algorithmic work.
3. **Surface existing MRM/RCA experience, translated to the vehicle domain** — the author has real field experience analyzing MRM/emergency-stop incidents on delivery robots and built an automated AEB root-cause-analysis system. This project re-expresses that hard-won judgment in vehicle-domain terms.

### Non-goals

- Not a certified safety product; no compliance claims.
- Not a perception/ML project (MVP injects faults at the ROS2 layer; no custom object detection).
- Not a photorealistic-scenario showcase; fidelity is a means, not the goal.

---

## 2. Success Criteria (MVP "done")

The MVP is done when **both** scenarios run end-to-end in CARLA and produce a quantitative verdict:

- **Scenario #1 — LiDAR signal loss:** vehicle detects loss within a bounded diagnostic latency, transitions `NOMINAL → DEGRADED → MRM → MRC`, decelerates to a controlled stop.
- **Scenario #2 — Comms/remote-link loss:** vehicle detects loss and applies a **different** fallback — a *deferred* controlled stop (continue in-lane to the next defined safe-stop point, then stop) rather than the *prompt* stop used for sensor loss — **when the ODD permits** — see §6.
- The **Evaluator** produces, per episode, a `report.json` + plots with: stopping distance, time-to-stop, peak deceleration, peak jerk, lane deviation, and an **MRM-trip verdict** (justified vs false-positive).
- The safety pipeline (Layer 1) has **unit + integration tests that pass without CARLA running**.
- A `docs/domain-bridge.md` "killer doc" exists (translation table + failure-mode→design-guard mapping).
- README carries the disclaimer and the claim structure of §7.
- The **Remote Ops Agent (Go)** maintains a real JSON-RPC session with a mock backend; cutting that link is what triggers Scenario #2's comms loss in the CARLA e2e run.

---

## 3. Architecture — "inside-out"

The riskiest, flakiest part of this project is the CARLA environment itself. Therefore the safety logic is built **independent of CARLA** and CARLA is integrated **last**. This makes progress robust to CARLA setup problems and keeps the core testable.

```
┌─ Layer 1: ROS2 Safety Pipeline (CARLA-agnostic — the core of the project) ──┐
│                                                                             │
│  sensor / heartbeat topics                                                  │
│        │                                                                    │
│        ▼                                                                    │
│  [Fault Injector] ──► [Safety Monitor] ──► /health                          │
│                                              │                              │
│                                              ▼                              │
│                                    [ADS Mode Manager (FSM)] ──► /ads_mode    │
│                                              │                              │
│  nominal control ───────────────► [Fallback Executor / Arbiter] ──► /cmd    │
│                                              │                              │
│                                    [Evaluator] (logs everything, judges)    │
│                                                                             │
│  ◄── everything above is fully driven + tested with synthetic topics/rosbag │
└─────────────────────────────────────────────────────────────────────────────┘
┌─ Layer 2: CARLA integration (data source + actuation) — connected LAST ─────┐
│  CARLA 0.9.16 server (native on Ubuntu 24.04 host, for GPU)                  │
│      ↕ CARLA native ROS2 interface (Fast DDS 2.11 / Humble-compatible)      │
│  ROS2 stack in Docker `osrf/ros:humble-desktop` (--network host)            │
│  CARLA autopilot / Traffic Manager = the "nominal driver" to fall back FROM │
└─────────────────────────────────────────────────────────────────────────────┘
┌─ Layer 3: Remote Ops / Agent layer (vehicle ↔ backend session) ─────────────┐
│  [Remote Ops Agent (Go)] ──JSON-RPC──► [Mock Backend server]                │
│    · connection FSM: disconnected→connecting→connected→degraded             │
│    · heartbeat, reconnect/backoff, telemetry up, remote-cmd down            │
│    · publishes link-health as /comms_heartbeat (via a thin ROS2 bridge)     │
│  Kill the backend / cut the link = a REALISTIC comms-loss fault             │
│  (M1: this source is a stub publisher; M2: swap in the real Go agent.)      │
└─────────────────────────────────────────────────────────────────────────────┘
```

**Why an arbiter over a full custom planner:** for the MVP the *nominal* driving is provided by CARLA's built-in autopilot. Our system observes health, decides mode, and **arbitrates** the final control command (forward nominal vs override with a fallback profile). This "handover / arbitration" is itself a listed nice-to-have skill for target roles, and keeps MVP scope tight.

**Two distinct state machines (clean boundary — a deliberate credibility point):** the **Mode Manager FSM** (Layer 1) makes the *safety decision* (`NOMINAL`/`MRM`/…) and is deterministic C++. The **Remote Ops Agent** (Layer 3) runs its *own* connection state machine (`disconnected→connecting→connected→degraded`) handling session/protocol concerns only. The agent does **not** make safety decisions — it merely feeds link-health into the pipeline. Separating "comms-middleware state" from "safety-decision state" is the correct division of responsibility and is called out explicitly in the docs.

---

## 4. Components

Each node has one responsibility and a fixed topic interface. Adding a scenario later = add a fault type + a fallback profile + an evaluator metric, without touching existing nodes.

| Node | Responsibility | In → Out | Lang |
|---|---|---|---|
| **Fault Injector** | Pass sensor/heartbeat through untouched; on command, drop / delay / corrupt it. Sim-agnostic. | `/carla/lidar`, `/carla/comms_heartbeat` → `/lidar`, `/comms_heartbeat` (+ `/inject` control) | C++ |
| **Safety Monitor** | Health-check each monitored input: timeout + N-consecutive-miss **debounce**. Emits per-source health. | `/lidar`, `/comms_heartbeat` → `/health` | C++ |
| **ADS Mode Manager** | FSM state transitions (see §5). Holds the **fault-class → fallback-profile** map. | `/health` → `/ads_mode` | C++ |
| **Fallback Executor / Arbiter** | If `NOMINAL`, forward nominal control; else override with the mode's fallback profile (decel/jerk-limited, pull-over vs stop-in-lane). | `/ads_mode` + nominal ctrl → `/cmd` | C++ |
| **Evaluator** | **Record each episode as a rosbag2 (`.db3`)**; on episode end — live *or* replayed from a recorded bag — compute vehicle metrics + MRM-trip verdict; write `report.json` + plots + a structured log. Runs **offline on recorded bags** (replay-and-analyze). | all topics → `.db3`, `report.json`, plots, log | Python |
| **Remote Ops Agent** | Maintain the vehicle↔backend session over JSON-RPC (heartbeat, reconnect/backoff, telemetry up, remote-cmd down); run its own connection FSM; publish link-health. Not safety-critical; isolated from the C++ core. | JSON-RPC ↔ backend → link-health | Go |
| **Mock Backend** | Minimal server the agent talks to; killing it / cutting the link is the realistic comms-loss fault. | JSON-RPC endpoint | Go |
| **Comms Bridge** | Thin ROS2 node: turns the Go agent's link-health into `/comms_heartbeat` (avoids immature Go ROS2 bindings). | agent health → `/comms_heartbeat` | C++/Py |

All tunables (timeouts, debounce N, decel/jerk limits, pull-over thresholds) live in **YAML config** — no magic numbers in code.

---

## 5. State Machine (ISO-grounded)

States: `NOMINAL → DEGRADED → MRM → MRC → RECOVERY`

- **NOMINAL** — all monitored inputs healthy; arbiter forwards nominal control.
- **DEGRADED** — a monitored input is *suspect* (within debounce window). Prepare; do not yet intervene. If the input recovers here, return to `NOMINAL`.
- **MRM (active)** — loss confirmed; arbiter executes the fallback profile for the **fault class**.
- **MRC (achieved)** — the minimal-risk condition is reached (e.g., stopped safely / pulled over).
- **RECOVERY** — terminal/optional; only from MRC and only if policy allows.

**Key design decision (documented as design rationale):** once **MRM is entered, commit to reaching MRC** even if the lost input returns mid-maneuver. Flapping inputs must not cause the vehicle to abort a safety maneuver repeatedly. Recovery back to NOMINAL is allowed only *before* MRM commitment (i.e., from DEGRADED).

**Fault-class → fallback-profile map (the vehicle-domain insight):**

| Fault class | Perception still available? | Default fallback (ODD-dependent) |
|---|---|---|
| Sensor loss (LiDAR) | No | Decelerate to a controlled **stop** promptly (jerk-limited) |
| Comms/remote-link loss | Yes (if not ODD-critical) | **Deferred stop**: continue in-lane to the next **defined safe-stop point**, then controlled stop (MRC). *(Lateral shoulder pull-over = extension, needs lateral planning.)* |

> **Codex guardrail (must be reflected in docs):** this mapping is **conditional, not a universal rule**. The correct fallback depends on **remaining sensing redundancy + the ODD**. If comms is *safety-relevant in the current ODD* (e.g., a V2X-required intersection, or a situation needing remote assistance), comms loss can and should trigger an immediate MRM too. The config models this as an ODD flag that can escalate the comms-loss fallback.

---

## 6. Scenarios (MVP = two)

1. **LiDAR signal loss → controlled stop.** Fault Injector drops `/lidar`. Monitor trips on timeout+debounce. Mode Manager → MRM (sensor-loss profile). Arbiter ramps braking within jerk limits to a stop. This is a **26262-flavored** case (treat as an E/E malfunction reaching a safe state).
2. **Comms/remote-link loss → deferred stop (ODD-permitting).** Fault Injector drops `/comms_heartbeat`. Monitor trips. Mode Manager → MRM with the **comms-loss profile** = continue in-lane to the next defined safe-stop point, then a jerk-limited stop; if the ODD flag marks comms as safety-critical, it escalates to the sensor-loss (prompt-stop) profile instead. (True lateral shoulder pull-over is an extension — it needs lateral planning beyond the MVP arbiter.) This case straddles **SOTIF** (functional insufficiency of a comms-dependent function) and demonstrates fault-class differentiation. *Injection has two paths:* the Fault Injector can drop `/comms_heartbeat` (deterministic, for unit/integration tests), or — the realistic e2e path — the **Remote Ops Agent (Layer 3)** loses its JSON-RPC session with the mock backend (kill the backend / cut the link).

**Extension scenarios (post-MVP, architecture already supports):**
- **#3 localization drift** — inject drift into the localization estimate; Monitor watches localization confidence. Plays to the author's EKF/sensor-fusion strength.
- **#4 camera misdetection (SOTIF)** — inject faults at the **perception-output level** (phantom obstacle, dropped detection, depth-noise spike) scheduled from a **field-derived triggering-conditions catalog**. **No detector/ML is built.** This deliberately targets the author's real strength — knowing *which situations* trigger depth-camera noise and object-detection false-positives (from field experience) — while staying out of deep-vision internals (the acknowledged gap). It is SOTIF by definition: known triggering conditions → functional insufficiency with no hardware fault. The triggering-conditions catalog becomes a documentation artifact (extends `docs/domain-bridge.md`).

---

## 7. Vehicle-domain framing — "safety case mini-package"

The project is framed not as "a simulator" but as a **miniature safety case**: the set of artifacts an automotive safety engineer actually produces. Staged so the MVP stays finishable.

### Documentation artifacts (staged)

| Artifact | MVP | Extension |
|---|---|---|
| `README.md` (+ informed-prototype disclaimer, claim structure) | ✅ | |
| `docs/domain-bridge.md` — robot→vehicle translation table **with a non-transferability column** + failure-mode→design-guard mapping (**killer doc**) | ✅ (concise) | expand |
| Fault-injection matrix + Evaluator plots (auto-produced in M4) | ✅ | |
| `SAFETY_CASE.md` — Item Definition, ODD, **illustrative** HARA snapshot, Safety Concept (monitor/mode-manager/arbiter responsibilities) | | ✅ |
| One **incident-derived** CARLA regression test + plots | | ✅ |

### Framing guardrails (from Codex functional-safety review — must be honored in all docs)

- **Design-rationale as claim-argument-evidence**, not storytelling: each guard = *requirement id + trigger condition + diagnostic latency + fallback + test evidence*.
- **Translation table must state non-transferability**: what does *not* carry over (e.g., robot low-speed "just stop" behavior does **not** transfer to road stopping-distance / rear-end-collision risk).
- **Do not use ASIL as a metric.** ASIL derives from HARA (severity/exposure/controllability), not from simulator output. Wording: "ASIL-oriented thinking; not an ASIL-rated implementation."
- **Keep 26262 vs SOTIF distinct**: E/E *malfunction* → 26262; *performance limitation / triggering condition* → SOTIF (LiDAR hardware dropout ≈ 26262; rain-degraded LiDAR performance ≈ SOTIF).
- **Incident reproduction = causal-pattern extraction**, anonymized + abstracted, never a reenactment of a specific former-employer event (NDA). Structure: field essence → vehicle abstraction → expected safe response → acceptance criteria → evidence.
- **Never** present CARLA results as proof of real-vehicle safety.

### Vehicle-specific metrics (Evaluator) — the strongest credibility lever

Stopping distance at speed, time-to-stop, peak deceleration, **peak jerk** (comfort + rear-end risk), lane deviation (did it stay in-lane during the maneuver), whether the defined safe-stop point was reached, and the **MRM-trip verdict** (justified vs false-positive). The trip-verdict is a direct descendant of the author's AEB automated RCA work, now in the vehicle domain: *why did we enter MRM, and was it warranted?*

### Evidence & data recording (layered)

Each episode produces layered evidence, mirroring a real RCA pipeline (and the author's prior AEB db3 analysis):

- **`.db3` (rosbag2)** — raw, replayable ground truth of every topic in the episode.
- **structured log** — per-node, timestamped diagnostics.
- **`report.json` + plots** — the computed metrics and MRM-trip verdict.

The Evaluator is **decoupled from live simulation**: it can compute the same report from a live run *or* from a recorded `.db3` bag (replay-and-analyze). This is deliberately the vehicle-domain re-expression of the author's automated AEB root-cause-analysis system, which analyzed recorded db3 logs at scale.

---

## 8. Error handling / edge cases

- **Debounce** on the Monitor so a single dropped frame does not trip MRM (timeout + N-consecutive-miss, both configurable).
- **Flapping inputs**: handled by the "commit to MRC once in MRM" rule (§5).
- **CARLA disconnect** is itself treated as a fault (a lost source), exercising the same pipeline.
- **Jerk-limited decel profiles**: fallback must respect a max-jerk to avoid unrealistic instantaneous braking.
- **ODD escalation**: comms-loss fallback escalates when the ODD flag marks comms as safety-critical.

---

## 9. Testing strategy (TDD)

Layer 1 is pure ROS2 logic and is tested **without CARLA**:

- **Mode Manager FSM** — table-driven unit tests over the full transition matrix (including the MRM-commit and flap cases).
- **Safety Monitor** — time-based tests for timeout + debounce, incl. false-trip avoidance.
- **Arbiter** — input/output unit tests: correct forwarding vs override per mode and fault class.
- **Fault Injector** — drop/delay/corrupt behaviors.
- **Pipeline integration** — synthetic topic publishers (and/or rosbag) drive the whole chain; assert on `/ads_mode` timeline and Evaluator output.
- **CARLA e2e** — one smoke test per scenario (LiDAR loss, comms loss) confirming the episode reaches MRC and a report is produced.

Target: fast unit tests (<100ms each), AAA structure, external deps mocked. Coverage goal 80%+ on Layer 1.

---

## 10. Environment & setup

- **Simulator:** CARLA **0.9.16** (UE4.26). Run flags: `-quality-level=Low -RenderOffScreen -nosound`. Avoid 0.10.0 (UE5, needs ~16GB VRAM; 12GB card cannot reliably load Town10).
- **ROS2 integration:** CARLA server **native on the Ubuntu 24.04 host** (GPU access) + all ROS2 nodes in a **Docker `osrf/ros:humble-desktop`** container with `--network host`. Rationale: CARLA's native `--ros2` interface is statically linked to Fast DDS 2.11 (Humble-compatible); **ROS2 Jazzy is a dead end today** (Fast DDS 2.14 causes multi-second stalls, open issue #9551). Prefer the **native ROS2 interface** over the legacy `carla-ros-bridge` (effectively unmaintained since 2022).
- **VRAM:** 12GB is comfortable for 0.9.16 + a ROS2 stack at low quality.
- **Known gotcha to smoke-test first:** Vulkan + `-RenderOffScreen` + Docker has a documented GameThread-timeout crash (issue #8079). **M0 must verify a rendered/off-screen run natively before committing**, with OpenGL off-screen as a fallback.
- Full research with URLs/versions: `~/.claude/docs/research/carla-mrm-feasibility.md`.

---

## 11. Language & tech decisions

- **C++ (rclcpp)** for the safety-critical nodes (Fault Injector, Safety Monitor, Mode Manager, Arbiter) — plays to the author's C++17/ROS2 strength and matches automotive expectations; the strongest signal lives in the safety core.
- **Python (rclpy)** for the Evaluator (analysis + matplotlib plots), where scripting/plotting ergonomics matter.
- **Build:** colcon workspace (ament_cmake for C++ packages, ament_python for the Evaluator).
- **Config:** YAML for all tunables.
- **Go** for the **Remote Ops Agent + mock backend** (Layer 3) — goroutine-based concurrency for heartbeat/reconnect/telemetry, a single static binary, and a deliberately new résumé signal. Kept **fully separate** from the safety-critical C++ core so it can never destabilize the safety path.
- **Go ↔ ROS2 boundary:** the agent does **not** use (immature) Go ROS2 bindings. It exposes link-health over a simple local channel; a **thin ROS2 bridge node** republishes it as `/comms_heartbeat`. The exact channel (UDS / local socket / gRPC) is decided in the implementation plan.
- *Languages confirmed:* C++ (safety core) + Python (Evaluator) + Go (agent + backend).

---

## 12. Repository layout (proposed)

```
carla-mrm-lab/
├── README.md                       # disclaimer + claim structure + demo GIFs
├── docs/
│   ├── domain-bridge.md            # killer doc: translation table + guards
│   ├── superpowers/specs/          # this spec
│   └── (SAFETY_CASE.md later)
├── ros2_ws/src/
│   ├── mrm_msgs/                   # Health, AdsMode, InjectCmd interfaces
│   ├── mrm_fault_injector/         # C++
│   ├── mrm_safety_monitor/         # C++
│   ├── mrm_mode_manager/           # C++ (FSM)
│   ├── mrm_arbiter/                # C++
│   ├── mrm_evaluator/              # Python
│   └── mrm_comms_bridge/           # C++/Py: Go-agent link-health → /comms_heartbeat
├── agent/                          # Go: Remote Ops Agent (vehicle↔backend session)
├── backend/                        # Go: mock backend server (JSON-RPC)
├── config/                         # YAML: thresholds, profiles, ODD flags
├── scenarios/                      # scenario launch + fault schedules
├── carla/                          # server launch scripts, Docker compose
└── tests/                          # synthetic-topic + rosbag fixtures
```

---

## 13. Milestones (MVP: two scenarios + Go Remote Ops Agent)

| # | Goal | CARLA? |
|---|---|---|
| **M0** | Environment smoke: CARLA 0.9.16 runs on host (Vulkan off-screen verified, OpenGL fallback known); Docker Humble container up; ROS2 ↔ CARLA topics visible in rviz2. **Isolated first to surface blockers.** | ✅ |
| **M1** | Layer 1 safety pipeline built **against synthetic topics**, TDD: msgs → Injector → Monitor → Mode Manager (FSM) → Arbiter → Evaluator (record + basic metrics). Both fault classes modeled; `/comms_heartbeat` fed by a **stub**. **No CARLA.** | ❌ |
| **M2** | Layer 3: **Remote Ops Agent (Go) + mock backend (JSON-RPC)** + thin ROS2 comms-bridge. Swap the stub for the real agent; backend-kill = realistic comms loss. Agent + connection FSM tested independently. **No CARLA.** | ❌ |
| **M3** | CARLA integration: autopilot as nominal driver; wire source/sink; run **Scenario #1 (LiDAR loss)** and **Scenario #2 (comms loss, via the real agent)** end-to-end to MRC. | ✅ |
| **M4** | Evaluator full report (stopping distance, decel, jerk, lane dev, MRM-trip verdict) from rosbag2 replay + demo GIFs + `docs/domain-bridge.md` + README with design rationale. | ✅ |

M1 **and** M2 are CARLA-independent by design, so an M0 (CARLA) stall never freezes the project. The Evaluator is built incrementally: record + basic metrics in M1 (needed for pipeline tests), full report/plots/verdict + docs in M4.

---

## 14. Risks & mitigations

| Risk | Mitigation |
|---|---|
| CARLA/Vulkan off-screen crash (#8079) | M0 smoke test first; OpenGL off-screen fallback |
| CARLA setup time-sink | Inside-out architecture: M1 proceeds without CARLA |
| Scope creep (safety-case docs) | Artifacts staged; MVP = 2 light docs only |
| Agent-in-MVP enlarges scope (deliberate choice) | Managed by build order: stub first (M1), real Go agent later (M2); the safety skeleton walks before the backend is built |
| Go toolchain + Go↔ROS2 bridge is new surface | Agent fully isolated from the C++ safety core; bridge kept thin; no Go ROS2 bindings |
| Over-preparation / not finishing | Walking-skeleton MVP; "done" defined in §2 |
| NDA / former-employer IP leak | Incident work is generalized causal patterns only (§7 guardrail) |
| Naive safety claims | Codex guardrails in §7 baked into every doc |

---

## 15. References

- Feasibility research (versions, URLs, ISO grounding): `~/.claude/docs/research/carla-mrm-feasibility.md`
- ISO 26262 (functional safety, E/E malfunction), ISO 21448 / SOTIF (functional insufficiency), SAE J3016 / ISO 23793-1:2024 (MRM/MRC framework).
- Reference-only prior art: CSLDepend/AVFI (fault injection, dormant), scope-lab-vu/ANTI-CARLA (adversarial scenarios, CARLA 0.9.10).
