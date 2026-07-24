# M3 — CARLA Integration (Layer 2) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Drive the M1 safety pipeline from a REAL CARLA 0.9.16 simulation: a custom bridge spawns an ego vehicle + LiDAR in CARLA, feeds the pipeline real sensor liveness + ego speed, lets CARLA autopilot drive nominally, and applies the Fallback Arbiter's `/cmd` to the vehicle during MRM. Killing the LiDAR must trip a real `NOMINAL → MRM` and physically decelerate the CARLA ego to a stop — proven by a deterministic e2e.

**Architecture (decided with Codex, 2026-07-23):** A **custom thin bridge** — NOT CARLA's native `--ros2` interface, NOT the legacy `carla-ros-bridge`. The bridge is a **native ROS2 Jazzy Python node on the host** using the CARLA `cp312` client wheel (host python is 3.12), connecting to the CARLA RPC server on `localhost:2000`. **The Docker-Humble container from the original design is dropped entirely** — CARLA runs in its container purely as the sim/RPC server; every ROS2 node (M1 pipeline + this bridge) runs in the existing native-Jazzy workspace. No cross-container DDS.

**Tech Stack:** ROS2 Jazzy (host, python 3.12), CARLA 0.9.16 (`carla-mrm:0.9.16` container, Xvfb + `-norhithread`), CARLA python client `cp312` wheel, `sensor_msgs`, `geometry_msgs`, `mrm_msgs`. Docker `--context default`.

## Global Constraints

- **CARLA container = simulator/RPC only.** All ROS2 (M1/M2 nodes + the bridge) run on the **host native Jazzy**. Do NOT reintroduce a Humble container or CARLA's native ROS2 interface.
- **Tick ownership (THE #1 design rule — Codex's named biggest risk):** exactly ONE component owns `world.tick()`. That is **the bridge**. CARLA runs in **synchronous mode** with a fixed `fixed_delta_seconds`. Each tick: (1) advance the sim, (2) publish sensor data produced this tick, (3) apply the most-recently-received `/cmd`. ROS callbacks are non-blocking; the bridge never blocks waiting on a ROS message while holding the tick, or the whole sim stalls.
- **Autopilot vs arbiter override:** in `NOMINAL`/`DEGRADED`, the ego is driven by CARLA Traffic Manager (`set_autopilot(True)`) and `/cmd` is NOT applied. On the FIRST transition into `MRM`, call `set_autopilot(False)` exactly once; for `MRM`/`MRC`, apply `/cmd` every tick via `VehicleControl`. NEVER `apply_control` while autopilot is on (ownership conflict).
- **No double jerk-limiting:** the Arbiter already jerk-limits the target speed. The bridge's `Twist → VehicleControl` mapping does saturation/sanity clamping only: `throttle=0, brake=clamp(kp*(current_speed - target_speed), 0, 1)` during MRM.
- **Real ego speed feeds `vehicle_stopped`:** the bridge publishes the ego's ACTUAL speed; the Mode Manager uses it (not commanded `/cmd`) — this resolves M1's documented carry-forward.
- **cp312 wheel gotchas:** the client wheel version must EXACTLY match the server (`0.9.16`); do not mix the old `.egg` with the wheel; `import carla` and `import rclpy` must both work in the SAME environment `ros2 run` uses; numpy is required for PointCloud2 packing.
- **Fail-safe direction preserved:** any bridge failure (CARLA disconnect, sensor callback stall, tick exception) must not leave the vehicle driving unsafely — on bridge loss the arbiter/monitor still see stale/absent inputs and trip MRM; the bridge on shutdown should command a brake.
- Python 3; English identifiers. Reuse M1/M2 packages unchanged where possible.

## Prerequisites (M0 — robust CARLA server + client env; verify before Task 1)

The exploratory M0 proved CARLA runs (windowed confirmed by user; headless Xvfb+`-norhithread` → RPC up in ~4s). Task 0 hardens it.

- [ ] **Commit the CARLA env** (`carla/Dockerfile`, `run_server.sh`, `run_windowed.sh`) as the first M3 commit.
- [ ] **Robust detached server** (Codex): do NOT run `xvfb-run` as PID 1 detached (CARLA dies, Xvfb lingers, RPC never opens). Add `carla/docker-compose.yml` with `init: true` (or explicit `tini`), a bash/tini PID-1 wrapping `xvfb-run … CarlaUE4.sh -norhithread`, ports `2000-2002`, and a **healthcheck** polling RPC port 2000. Verify `docker compose up -d` → healthy → RPC 2000 reachable → stays up ≥60s.
- [ ] **CARLA client in the Jazzy env:** install the `cp312` wheel so it imports alongside rclpy in the environment `ros2 run` uses (e.g. `pip install --user carla/carla-0.9.16-cp312-*.whl`, or a venv with `--system-site-packages`). Verify: `python3 -c "import carla, rclpy; print(carla.__path__)"` in a sourced Jazzy shell.
- [ ] Confirm M1+M2 still green on this branch (`colcon test --merge-install` → 38 tests, 0 failures) — no regression baseline.

## File Structure

```
carla-mrm-lab/
├── carla/
│   ├── Dockerfile  run_server.sh  run_windowed.sh   # (exist; commit in Task 0)
│   └── docker-compose.yml                           # NEW: robust CARLA service + healthcheck
├── ros2_ws/src/
│   └── mrm_carla_bridge/                            # NEW (ament_python, Jazzy host node)
│       ├── mrm_carla_bridge/control_map.py          # PURE: Twist(target speed) -> VehicleControl(throttle/brake)
│       ├── mrm_carla_bridge/bridge_node.py          # CARLA client: tick owner, spawn ego+lidar, pub/sub
│       ├── test/test_control_map.py                 # pure unit tests (no CARLA, no ROS)
│       ├── setup.py  package.xml
│   └── mrm_bringup/launch/pipeline_carla.launch.py  # NEW: bridge + injector + monitor + mode_manager + arbiter
│   └── mrm_mode_manager/…                            # MODIFY: consume real ego speed for vehicle_stopped
```

**Topic contract (M3):**

| Topic | Type | Producer | Consumer |
|---|---|---|---|
| `/carla/lidar` | `sensor_msgs/PointCloud2` | **bridge** (CARLA LiDAR) | fault_injector → `/lidar` → monitor |
| `/carla/ego_speed` | `std_msgs/Float32` (m/s) | **bridge** (real ego speed) | mode_manager (vehicle_stopped) |
| `/cmd_nominal` | `geometry_msgs/Twist` | **bridge** (autopilot state / target) | arbiter |
| `/ads_mode` | `mrm_msgs/AdsMode` | mode_manager | **bridge** (autopilot toggle + apply) + arbiter |
| `/cmd` | `geometry_msgs/Twist` | arbiter | **bridge** (→ VehicleControl on ego) |
| `/comms_heartbeat` | `mrm_msgs/Heartbeat` | M2 bridge (or stub) | monitor |

---

### Task 1: `mrm_carla_bridge` package + pure `control_map` (TDD)

**Files:** Create `ros2_ws/src/mrm_carla_bridge/mrm_carla_bridge/control_map.py`, `test/test_control_map.py`, `setup.py`, `package.xml`.

**Interfaces — Produces:** pure `speed_to_control(target_speed, current_speed, cfg) -> Control` where `Control = namedtuple('Control', 'throttle brake steer')`, and `cfg = ControlCfg(kp, max_brake, creep_throttle)`. No CARLA, no ROS imports. Logic: if `target_speed <= 0.05` → full-ish brake to stop (`throttle=0, brake=clamp(kp*(current_speed),0,max_brake)`); elif `current_speed > target_speed` → `throttle=0, brake=clamp(kp*(current_speed-target_speed),0,max_brake)`; else → mild throttle toward target. Steering passthrough (0 for MVP straight-line stop).

- [ ] **Step 1: failing test** `test_control_map.py`: braking when current>target (brake>0, throttle==0); full stop at target≈0 while moving (brake>0); no brake when already at/below target; brake clamped ≤ max_brake; monotonic (bigger overspeed → ≥ brake).
- [ ] **Step 2:** `cd ros2_ws/src/mrm_carla_bridge && python3 -m pytest test/test_control_map.py -q` → FAIL (import).
- [ ] **Step 3:** implement `control_map.py` (pure).
- [ ] **Step 4:** pytest → PASS.
- [ ] **Step 5: commit** `feat(carla-bridge): pure Twist->VehicleControl mapping + tests`.

---

### Task 2: Bridge node — CARLA client, tick owner, ego + LiDAR, pub/sub

**Files:** Create `mrm_carla_bridge/bridge_node.py`; `setup.py` console_script `carla_bridge_node` (named `carla_bridge_node`, not `bridge_node`, to avoid colliding with mrm_comms_bridge's `bridge_node` in the shared merge-install `bin/`).

**Interfaces — Consumes:** `control_map.speed_to_control`; CARLA python API. **Produces:** the `bridge_node` that: connects `localhost:2000`; sets **synchronous mode** (`settings.synchronous_mode=True; settings.fixed_delta_seconds=0.05`) and a Traffic Manager in sync mode; spawns ego (`vehicle.*`) + a `sensor.lidar.ray_cast` attached to it; registers the LiDAR callback to stash the latest scan; runs a fixed-rate loop that OWNS `world.tick()`.

Each loop iteration (the tick owner):
1. `world.tick()`.
2. Publish `/carla/lidar` (PointCloud2 from the latest LiDAR scan) and `/carla/ego_speed` (Float32 = `ego.get_velocity()` magnitude).
3. Publish `/cmd_nominal` (in NOMINAL, reflect autopilot intent — for MVP a constant target speed Twist is fine since autopilot actually drives).
4. Apply control based on the latest `/ads_mode`: NOMINAL/DEGRADED → ensure `set_autopilot(True)`, do not apply `/cmd`; on first MRM tick → `set_autopilot(False)`; MRM/MRC → `ego.apply_control(speed_to_control(latest_cmd.linear.x, current_speed, cfg))`.
5. `rclpy.spin_once(timeout_sec=0)` (non-blocking) so callbacks (`/ads_mode`, `/cmd`) update state WITHOUT blocking the tick.

- [ ] **Step 1:** implement `bridge_node.py` per above (guard all CARLA calls; on shutdown set `synchronous_mode=False`, destroy actors, and command a brake). Config via ROS params (`host`, `port`, `fixed_delta`, `kp`, `max_brake`, `target_speed`).
- [ ] **Step 2: manual smoke** (CARLA server up via Task 0): `ros2 run mrm_carla_bridge carla_bridge_node` → confirm `/carla/lidar` (`ros2 topic hz /carla/lidar`) and `/carla/ego_speed` publish, and the ego drives (autopilot) in the CARLA window.
- [ ] **Step 3: commit** `feat(carla-bridge): sync-mode tick-owner node (ego+lidar, autopilot, /cmd override)`.

*(No unit test for the node itself — the pure logic is in Task 1; node correctness is proven by the Task 4 e2e.)*

---

### Task 3: Wire into the M1 pipeline (+ real ego speed for vehicle_stopped)

**Files:** Modify `mrm_mode_manager/src/mode_manager_node.cpp` (subscribe `/carla/ego_speed`, use it for `vehicle_stopped` instead of `/cmd`); create `mrm_bringup/launch/pipeline_carla.launch.py`.

- [ ] **Step 1:** In `mode_manager_node.cpp`, add a `/carla/ego_speed` (`std_msgs/Float32`) subscription; set `vehicle_stopped` from real speed (`|speed| < stop_speed_eps` AND a speed sample has been received — keep the fail-safe "no evidence → not stopped" default). Keep the `/cmd` fallback for the synthetic pipeline (param `speed_source: cmd|ego_speed`, default `ego_speed` for this launch). Rebuild; existing FSM unit tests unaffected (pure class unchanged).
- [ ] **Step 2:** Write `pipeline_carla.launch.py`: launch `bridge_node` + `fault_injector` + `safety_monitor` (monitor.yaml) + `mode_manager` (speed_source=ego_speed) + `arbiter`. (CARLA server started separately via `carla/docker-compose.yml` — the launch assumes RPC 2000 is up.)
- [ ] **Step 3:** manual: start CARLA (compose) → `ros2 launch mrm_bringup pipeline_carla.launch.py` → confirm `/ads_mode`==NOMINAL, ego driving.
- [ ] **Step 4: commit** `feat(mode-manager,bringup): real ego-speed vehicle_stopped + CARLA pipeline launch`.

---

### Task 4: Deterministic CARLA e2e — LiDAR loss → MRM → ego stops

**Files:** Create `mrm_bringup/test/test_carla_e2e.py` (launch_testing, or a scripted pytest driving the running stack).

- [ ] **Step 1: e2e test.** With CARLA (sync mode, bridge owns tick) + the pipeline up: (a) assert `/ads_mode`==NOMINAL and ego speed > 0 (autopilot driving); (b) inject LiDAR loss via `/inject` DROP (reuse M1 injector) — monitor stops seeing `/lidar`; (c) within a bounded number of ticks assert `/ads_mode` reaches `MRM` with `FC_SENSOR`; (d) assert `/carla/ego_speed` monotonically decreases to ≈0 (real physical stop). Determinism: sync mode + fixed_delta; the bridge owns tick; fixed injection tick.
- [ ] **Step 2:** run it → GREEN. Confirm M1 synthetic e2e + M2 remote-ops e2e still pass (no regression).
- [ ] **Step 3: commit** `feat(bringup): CARLA e2e — LiDAR loss trips MRM and physically stops the ego`.

---

## Self-Review (against Codex guidance + spec)

- Custom bridge on native Jazzy, no Humble container ✅ (Codex #1,#2). Tick ownership fixed to the bridge as an explicit global constraint ✅ (Codex #6,#8 — the named biggest risk). Autopilot toggle-once + apply-control-in-MRM ✅ (#4). Control mapping = clamp only, no double jerk-limit ✅ (#5). Real ego speed → vehicle_stopped resolves the M1 carry-forward ✅. Robust detached server via compose+tini+healthcheck ✅ (#7). Sync-mode e2e with single tick owner ✅ (#9).
- **Deferred / risks:** LiDAR-loss injection reuses the M1 `/inject` DROP at the ROS layer (not destroying the CARLA sensor) — keeps parity with M1 and is deterministic; destroying the real sensor is a future variant. cp312-wheel-in-jazzy import must be verified in Task 0 (biggest practical unknown). Comms scenario (#2) via M2 agent against CARLA is a follow-up after the LiDAR e2e lands.
- No placeholders: Task 1 has concrete test cases + mapping logic; Tasks 2-4 specify the tick loop, autopilot rule, topic contract, and assertions. Node-level code emerges in Task 2 execution (integration, proven by the e2e) rather than being fully transcribed here — deliberate for a CARLA-integration milestone.
