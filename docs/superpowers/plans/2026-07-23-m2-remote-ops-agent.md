# M2 — Remote Ops Agent (Layer 3) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Replace M1's stub `/comms_heartbeat` publisher with a realistic Layer 3: a **Go Remote Ops Agent** that holds a JSON-RPC session with a **mock backend**, and a thin **ROS2 Python bridge** that republishes the agent's link-health as `/comms_heartbeat`. Killing the backend drops the session → the agent stops pulsing → the bridge goes silent → the M1 Safety Monitor trips comms-LOST → MRM. This makes Scenario #2 a genuine lost-server-session instead of a dropped topic.

**Architecture:** Three processes, none linked to the C++ safety core. `mock-backend` (Go, JSON-RPC 2.0 server over newline-delimited TCP) ↔ `remote-ops-agent` (Go, JSON-RPC client running a **pure connection state machine** + thin transport). The agent emits a **positive "alive" pulse** (NDJSON) over a **Unix-domain socket** only while its session is truly alive. A `mrm_comms_bridge` (Python/rclpy) reads that UDS and republishes `mrm_msgs/Heartbeat` on `/comms_heartbeat` **only while pulses are fresh** (its own freshness timeout). Link-down is represented by **silence**, never a "down" message.

**Tech Stack:** Go 1.21+ (stdlib only — `net`, `encoding/json`, `testing`; no external deps), Python 3 rclpy for the bridge, ROS2 (native Jazzy for M2 dev, `--merge-install`). Go builds **standalone** (`go build`), not through colcon.

## Global Constraints

- **The Go agent/backend MUST NOT link or import ROS2.** Isolation is absolute: the only path from Go into ROS2 is the UDS pulse → Python bridge → `/comms_heartbeat`.
- **Fail-safe direction is invariant:** every failure mode — agent crash, backend crash, UDS disconnect, JSON parse error, session lease expiry, connection drop — MUST resolve to "no fresh pulse" → bridge stops publishing → Monitor trips comms-LOST → MRM. There is no failure path that keeps `/comms_heartbeat` alive when the backend is gone.
- **Link-up is a positive pulse; link-down is silence.** The bridge republishes `/comms_heartbeat` ONLY on a fresh `alive` pulse. A `down`/`degraded` message may be logged but MUST NOT itself cause a publish, and its absence (silence) is the authoritative down signal.
- **Pure state machine, thin I/O** (mirrors Layer 1): `internal/session` is pure Go (no `net`, no `time.Now`, no `time.Sleep`) and is table-unit-tested; sockets/timers/backoff-sleeps live in `transport.go`/`agent.go`.
- **Remote commands never bypass safety.** `remote.command` from the backend is advisory input only; the C++ Safety Monitor / Mode Manager remain the sole safety authority. (For M2, remote commands are received + acked + logged; they do not touch `/cmd` or the FSM.)
- **No magic numbers:** all timing (heartbeat period, lease, backoff, bridge freshness) from flags/env/params, not hardcoded literals in logic.
- **Timing contract (derived from the actual M1 `config/monitor.yaml`, verified in Task 0):** the M1 monitor trips comms-LOST at ~`comms.timeout_sec` + `consecutive_miss_threshold`/`tick_hz`. The agent's session-death detection + bridge freshness timeout MUST be comfortably shorter than the monitor timeout so heartbeats stop well before the monitor deadline. Target values (adjust in Task 0 to keep ≥2× margin against the real monitor timeout): agent heartbeat **100 ms**, backend session lease **300 ms**, agent connection-loss detection ≤ **300 ms**, bridge freshness timeout **250 ms**, e2e deadline **2.5 s**.
- Go: `gofmt`-clean, `go vet`-clean; English identifiers.

---

## Prerequisites (Task 0 — runbook, verify before Task 1)

- [ ] Confirm Go toolchain: `go version` (need ≥1.21). If absent, install via `apt-get install -y golang-go` or a Go tarball; record the version.
- [ ] **Read the real monitor timing** and lock the contract: open `config/monitor.yaml` and note `comms.timeout_sec`, `comms.consecutive_miss_threshold`, `tick_hz`. Compute the monitor's comms-LOST latency = `timeout_sec + consecutive_miss_threshold / tick_hz`. Confirm the timing-contract numbers above give ≥2× margin (bridge-freshness + agent-detection ≪ monitor latency). If not, adjust the M2 constants (NOT the monitor) and record the final numbers in the plan's config file.
- [ ] Confirm the M1 workspace still builds/tests green on this branch: `cd ros2_ws && colcon build --merge-install && source install/setup.bash && colcon test --merge-install && colcon test-result` (expect 30 tests, 0 failures) — M2 must not regress M1.

---

## File Structure

```
carla-mrm-lab/
├── remote_ops/                       # single Go module (standalone build; NOT colcon)
│   ├── go.mod                        # module github.com/minwoo1213/carla-mrm-lab/remote_ops (Go, stdlib only)
│   ├── internal/
│   │   ├── session/
│   │   │   ├── state_machine.go      # PURE: states, events, transitions, backoff calc — no net/time
│   │   │   └── state_machine_test.go # table-driven unit tests
│   │   ├── rpc/
│   │   │   └── protocol.go           # JSON-RPC 2.0 structs + method-name consts (shared agent/backend)
│   │   └── transport/
│   │       └── jsonrpc_conn.go       # newline-delimited JSON-RPC over a net.Conn (thin I/O)
│   ├── cmd/
│   │   ├── agent/main.go             # agent: dial backend, run SM, emit UDS alive-pulse
│   │   └── backend/main.go           # mock backend: JSON-RPC server, session lease, killable
│   └── README.md                     # build/run notes
├── ros2_ws/src/
│   └── mrm_comms_bridge/             # Python rclpy: UDS alive-pulse → /comms_heartbeat (fresh only)
│       ├── mrm_comms_bridge/bridge_node.py
│       ├── test/test_freshness.py    # pure freshness-gate unit test (no ROS)
│       ├── setup.py  package.xml
├── config/
│   └── remote_ops.yaml               # timing constants (heartbeat/lease/backoff/freshness) — single source
```

**Interfaces / contracts (fixed for all tasks):**

- **UDS path:** `/tmp/mrm_remote_ops.sock` (configurable). Agent = server, bridge = client (reconnects if agent restarts).
- **Alive pulse (agent → bridge, NDJSON, one JSON object per line):** `{"type":"alive","seq":<uint>,"ts_ns":<int>}`. Emitted at the heartbeat period ONLY while the session state is `Connected`. No pulse in any other state.
- **JSON-RPC (agent ↔ backend, JSON-RPC 2.0, newline-delimited over TCP):**
  - `agent.register()` → result `{"session_id":str,"heartbeat_period_ms":int,"lease_ms":int}`
  - `agent.heartbeat({"session_id":str,"seq":uint})` → result `{"ack_seq":uint}` (backend rejects/《errors》 if session unknown/expired)
  - `agent.telemetry({"session_id":str,...})` → result `{}` (notification-like; fire-and-forget ok)
  - backend → agent notification `remote.command({"cmd":str,"args":{...}})` (advisory; agent acks via `agent.commandAck`)
- **`/comms_heartbeat`:** `mrm_msgs/Heartbeat{header, seq}` — the same topic/type M1's monitor already consumes (do not change M1).

---

### Task 1: Go module scaffold + JSON-RPC protocol types

**Files:** Create `remote_ops/go.mod`, `remote_ops/internal/rpc/protocol.go`, `remote_ops/internal/rpc/protocol_test.go`, `remote_ops/README.md`.

**Interfaces — Produces:** `rpc.Request`/`rpc.Response`/`rpc.Error` structs (JSON-RPC 2.0), method-name constants (`MethodRegister="agent.register"`, etc.), and typed params/result structs (`RegisterResult`, `HeartbeatParams`, `HeartbeatResult`, `RemoteCommand`). Consumed by Tasks 3 & 4.

- [ ] **Step 1: Write failing test** `protocol_test.go` — marshal a `Request{JSONRPC:"2.0",ID:1,Method:MethodRegister}` and assert the JSON is `{"jsonrpc":"2.0","id":1,"method":"agent.register"}` (field order via struct tags), and round-trip unmarshal a `HeartbeatResult{AckSeq:7}`.
- [ ] **Step 2:** `cd remote_ops && go test ./internal/rpc/` → FAIL (package/types missing).
- [ ] **Step 3:** Write `go.mod` (`module github.com/minwoo1213/carla-mrm-lab/remote_ops`, `go 1.21`) and `protocol.go` with the structs + constants above (JSON-RPC 2.0: `jsonrpc`, `id`, `method`, `params`, `result`, `error{code,message}`). `README.md`: one-paragraph build/run note.
- [ ] **Step 4:** `go test ./internal/rpc/` → PASS. Also `gofmt -l .` (empty) and `go vet ./...`.
- [ ] **Step 5: Commit** `feat(remote_ops): Go module + JSON-RPC 2.0 protocol types`.

---

### Task 2: Pure connection state machine (`internal/session`)

**Files:** Create `remote_ops/internal/session/state_machine.go`, `state_machine_test.go`.

**Interfaces — Produces:** `type State int` (`Disconnected, Connecting, Connected, Degraded`); `type Event int` (`DialStarted, Registered, HeartbeatAcked, HeartbeatTimeout, ConnLost, BackoffElapsed`); `type Action int` (`EmitAlive, SuppressAlive, ScheduleBackoff, Dial`); `type SM struct{...}` with `func New(cfg Config) *SM`, `func (s *SM) Handle(e Event) []Action`, `func (s *SM) State() State`, and `func (s *SM) Backoff(attempt int) time.Duration` computed purely (deterministic; jitter disabled/seeded — pass a seed in Config). NO `net`, NO `time.Now`, NO `time.Sleep`.

- [ ] **Step 1: Write failing table-driven test** covering: initial=`Disconnected`; `DialStarted`→`Connecting`; `Registered`→`Connected` + action `EmitAlive`; `HeartbeatTimeout` while `Connected`→`Degraded` + action `SuppressAlive`; `ConnLost`→`Disconnected` + `SuppressAlive`+`ScheduleBackoff`; `BackoffElapsed`→`Connecting`+`Dial`; and that **no path emits `EmitAlive` except entering `Connected`** (the fail-safe invariant). Assert `Backoff(0)<Backoff(1)<Backoff(2)` and capped.
- [ ] **Step 2:** `go test ./internal/session/` → FAIL.
- [ ] **Step 3:** Implement the pure SM (explicit transition switch; backoff = `min(base<<attempt, max)`).
- [ ] **Step 4:** `go test ./internal/session/` → PASS; `go vet`.
- [ ] **Step 5: Commit** `feat(remote_ops): pure connection state machine + table tests`.

---

### Task 3: JSON-RPC transport + agent orchestration + UDS alive-pulse

**Files:** Create `remote_ops/internal/transport/jsonrpc_conn.go`, `remote_ops/cmd/agent/main.go`. Create/extend `config/remote_ops.yaml` (timing constants). Add a Go integration test `remote_ops/cmd/agent/agent_integration_test.go` (uses a fake in-process backend or the real one from Task 4 — if Task 4 not yet present, use a minimal fake TCP server in the test).

**Interfaces — Consumes:** `rpc.*` (Task 1), `session.*` (Task 2). **Produces:** the `remote-ops-agent` binary: dials backend TCP, calls `agent.register`, then heartbeats at `heartbeat_period_ms`, feeding acks/timeouts/conn-loss as `session.Event`s into the SM; while state==`Connected` it writes `{"type":"alive","seq":N,"ts_ns":...}` NDJSON lines to the UDS at each heartbeat; on any non-Connected state it stops writing (silence) and closes/reopens per backoff.

- [ ] **Step 1: Write failing integration test** — start a fake backend TCP server that answers `agent.register` then acks N heartbeats then **stops acking** (simulates death); run the agent pointed at it + a temp UDS; assert (a) alive pulses appear on the UDS while acking, (b) pulses **stop within `lease`+margin** after acks stop. (Poll the UDS as a client in the test.)
- [ ] **Step 2:** `go test ./cmd/agent/` → FAIL.
- [ ] **Step 3:** Implement `jsonrpc_conn.go` (newline framing: `bufio.Scanner`/`Writer`, one JSON object per line, request/response correlation by `id`, read deadline = lease) and `cmd/agent/main.go` (flags/env from `config/remote_ops.yaml` values or `--flags`; the orchestration loop wiring transport events → SM → UDS writer). Heartbeat-ack read deadline = `lease_ms`; on timeout emit `HeartbeatTimeout`; on read/write error emit `ConnLost`.
- [ ] **Step 4:** `go test ./cmd/agent/` → PASS; `gofmt`/`vet`.
- [ ] **Step 5: Commit** `feat(remote_ops): agent transport + orchestration + UDS alive-pulse`.

---

### Task 4: Mock backend (JSON-RPC server, killable, session lease)

**Files:** Create `remote_ops/cmd/backend/main.go`, `remote_ops/cmd/backend/backend_test.go`.

**Interfaces — Produces:** the `mock-backend` binary: listens TCP (`--addr`), handles `agent.register` (issues `session_id`, returns `heartbeat_period_ms`/`lease_ms`), `agent.heartbeat` (acks `seq`, refuses if session expired/unknown), `agent.telemetry` (accepts). Tracks a per-session lease (expires if no heartbeat within `lease_ms`). Exits cleanly on SIGTERM; test-killable via SIGKILL. Optionally sends a `remote.command` notification on a flag/timer (advisory).

- [ ] **Step 1: Write failing test** — in-process: connect a raw TCP client, send `agent.register`, assert a well-formed result with a session_id + timing fields; send `agent.heartbeat{seq:1}`, assert `ack_seq:1`; send a heartbeat with an unknown session_id, assert a JSON-RPC error.
- [ ] **Step 2:** `go test ./cmd/backend/` → FAIL.
- [ ] **Step 3:** Implement the backend (goroutine per connection; session map; lease tracked with a timer; newline JSON-RPC framing reusing `internal/rpc` + `internal/transport`).
- [ ] **Step 4:** `go test ./cmd/backend/` → PASS; `gofmt`/`vet`. Then a manual smoke: run backend, run agent, confirm UDS pulses; SIGKILL backend, confirm pulses stop.
- [ ] **Step 5: Commit** `feat(remote_ops): mock JSON-RPC backend with session lease`.

---

### Task 5: ROS2 comms bridge (`mrm_comms_bridge`, Python)

**Files:** Create `ros2_ws/src/mrm_comms_bridge/mrm_comms_bridge/bridge_node.py`, `mrm_comms_bridge/freshness.py` (pure), `test/test_freshness.py`, `setup.py`, `package.xml`.

**Interfaces — Consumes:** the UDS alive-pulse (Task 3). **Produces:** a bridge node that connects (and reconnects) to the UDS, parses `alive` NDJSON lines, and publishes `mrm_msgs/Heartbeat` on `/comms_heartbeat` **only while the last alive pulse is fresher than `freshness_timeout`**. A pure `FreshnessGate` (last_seen + timeout → should_publish) is unit-tested without ROS. All error paths (UDS not present, connect fail, parse error, silence) → no publish.

- [ ] **Step 1: Write failing pure test** `test_freshness.py` — `FreshnessGate(timeout=0.25)`: `update(now=1.0, last_pulse=0.95)` → publish True; `update(now=1.0, last_pulse=0.5)` → publish False (stale); no-pulse-ever → False.
- [ ] **Step 2:** `cd ros2_ws/src/mrm_comms_bridge && python3 -m pytest test/test_freshness.py -q` → FAIL.
- [ ] **Step 3:** Write `freshness.py` (pure) then `bridge_node.py` (asyncio/thread UDS reader thread updates `last_pulse_ts`; a timer at ~2×heartbeat rate calls the gate and publishes `Heartbeat` with an incrementing seq when fresh). `setup.py` console_script `bridge_node`; `package.xml` ament_python, exec_depend `rclpy`,`mrm_msgs`.
- [ ] **Step 4:** `python3 -m pytest test/test_freshness.py -q` → PASS; `colcon build --merge-install --packages-select mrm_comms_bridge`.
- [ ] **Step 5: Commit** `feat(comms-bridge): UDS alive-pulse → /comms_heartbeat freshness bridge`.

---

### Task 6: End-to-end — real comms-loss via backend kill

**Files:** Create `ros2_ws/src/mrm_bringup/launch/pipeline_remote_ops.launch.py` (extends M1's pipeline: starts backend + agent + bridge instead of the synthetic comms stub, keeps synthetic lidar + the safety pipeline), `ros2_ws/src/mrm_bringup/test/test_remote_ops_e2e.py` (launch_testing). Update `config/remote_ops.yaml` if needed.

**Interfaces — Consumes:** everything above + M1 pipeline. **Produces:** proof that killing the backend trips comms-LOST → MRM.

- [ ] **Step 1: Write failing e2e test** — launch backend+agent+bridge+monitor+mode_manager (+arbiter). Assert `/ads_mode` == `NOMINAL` for ~1 s (heartbeats flowing via the real chain). Then **SIGKILL the backend process**; within the deadline (2.5 s) assert `/ads_mode` reaches `MRM` (comms fault class). Use the Task-0 timing contract; disable backoff jitter (seed) so it's deterministic; do not restart the backend.
- [ ] **Step 2:** Run it → FAIL (launch file missing).
- [ ] **Step 3:** Write the launch file (Go binaries started via absolute paths from `remote_ops/` build output — `go build -o` into a known dir the launch resolves; the Go procs are plain `ExecuteProcess`, the bridge is a `Node`). Wire the agent UDS path + timing from `config/remote_ops.yaml`.
- [ ] **Step 4:** `colcon build --merge-install && colcon test --merge-install --packages-select mrm_bringup && colcon test-result` → the new e2e passes; **and the M1 synthetic e2e still passes** (no regression).
- [ ] **Step 5: Commit** `feat(bringup): real remote-ops comms-loss e2e (backend kill → MRM)`.

---

## Self-Review (against the plan intent)

- Fail-safe invariant covered: Task 2 asserts no `EmitAlive` off the `Connected` path; Task 3 asserts pulses stop on ack-silence; Task 5 asserts stale/absent → no publish; Task 6 asserts backend-kill → MRM. ✅
- Isolation: Go module standalone, no ROS import (Tasks 1–4); only the Python bridge touches ROS (Task 5). ✅
- Pure/IO split mirrors Layer 1: `session` (Task 2) and `FreshnessGate` (Task 5) are pure + unit-tested. ✅
- Timing contract is derived from the real monitor values in Task 0 (not assumed). ✅
- No M1 regression gate in Task 0 and Task 6. ✅
- Placeholder scan: timing numbers are provisional and explicitly reconciled in Task 0; not left as TODO. Go code steps show the framing/deadline approach rather than full listings — acceptable for a TDD Go milestone, but each step names the exact test assertions and the exact structs/among methods to implement.
