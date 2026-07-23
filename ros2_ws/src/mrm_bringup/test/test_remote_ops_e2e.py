"""End-to-end integration test for the REAL remote-ops comms chain (M2
capstone).

Brings up pipeline_remote_ops.launch.py -- the mock backend + remote-ops
agent (real Go binaries, Tasks 1-4) + the real Python comms bridge (Task 5)
+ the M1 safety pipeline (synthetic LiDAR source, fault injector, safety
monitor, mode manager) -- via launch_testing, then proves that SIGKILLing
the mock backend process (the primary way this lab simulates backend
failure; see remote_ops/cmd/backend/main.go's package doc) is detected
through the *entire* real chain and drives /ads_mode NOMINAL -> MRM with
fault_class == FC_COMMS, while LiDAR stays healthy throughout (so this
isolates comms as the only fault source). This is the M2 capstone gate.

Fail-safe invariant this test is the capstone proof of: killing the
backend, and ONLY the backend (no ROS-level fault injection, no synthetic
comms stub), must be sufficient to trip comms-LOST through
agent -> UDS -> bridge -> safety_monitor -> mode_manager.
"""
import os
import shutil
import signal
import subprocess
import tempfile
import time
import unittest
import uuid

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing
import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_share_directory
from mrm_msgs.msg import AdsMode, Heartbeat
from rclpy.node import Node

# How long to wait for the mock-backend OS process to appear (via /proc
# scan) after launch starts it, before giving up.
_BACKEND_PID_DISCOVERY_TIMEOUT_S = 10.0

# How long to observe /ads_mode before killing the backend: long enough for
# the real agent -> UDS -> bridge -> safety_monitor -> mode_manager chain to
# settle into NOMINAL (comms.timeout_sec=0.5s + 3-miss debounce means the
# very first health ticks could plausibly report SUSPECT before the first
# real pulse arrives; ~1.2s gives ample margin beyond that).
_SETTLE_S = 1.2

# Deadline (from the moment the backend is SIGKILLed) within which /ads_mode
# must reach MRM. Task 0's timing contract: bridge freshness_timeout_s=0.25s
# + safety_monitor comms.timeout_sec=0.5s + 3 consecutive misses @ 20Hz
# (~0.15s) puts the real worst case at well under 1.5s; 2.5s leaves
# generous headroom without being so loose it would mask a real regression.
_POST_KILL_DEADLINE_S = 2.5

# Minimum number of /comms_heartbeat seq increments this test requires to
# have been observed during the _SETTLE_S window, to prove that the
# settle-window NOMINAL reading (below) reflects REAL pulses having flowed
# all the way backend -> agent -> UDS -> bridge -> /comms_heartbeat, and not
# merely safety_monitor's own startup grace (it seeds last_comms_=now() at
# construction, so it reads "healthy" for its first comms.timeout_sec=0.5s
# even with zero heartbeats -- a fully-broken chain would false-pass without
# this check). The bridge publishes at publish_rate_hz=20Hz once the chain
# is genuinely alive, so 1.2s of real settle time yields up to ~24 ticks;
# requiring only 10 leaves generous headroom for discovery/connect latency
# at the start of the settle window while still being far more than the
# ~0 ticks a broken chain would produce.
_MIN_HEARTBEAT_SEQ_ADVANCE_DURING_SETTLE = 10


def _find_remote_ops_dir(start_file: str) -> str:
    """Locate the repo's remote_ops/ Go module by walking upward from this
    test file's own on-disk location.

    Unlike the launch file (which may run from either the source tree or
    the merge-install share tree), colcon/launch_testing always invokes
    this test file directly from its source location
    (ros2_ws/src/mrm_bringup/test/...), so a plain upward walk is enough --
    no ament_index fallback is needed here.
    """
    here = os.path.dirname(os.path.realpath(start_file))
    for _ in range(10):
        candidate = os.path.join(here, 'remote_ops')
        if os.path.isfile(os.path.join(candidate, 'go.mod')):
            return candidate
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    raise RuntimeError(
        f'could not locate remote_ops/ (Go module) by walking upward from {start_file}')


def _resolve_go_toolchain() -> str:
    """Resolve the Go toolchain: prefer the userland install this lab's
    environment documents ($HOME/.local/go/bin/go), fall back to PATH.
    """
    home = os.environ.get('HOME', os.path.expanduser('~'))
    userland_go = os.path.join(home, '.local', 'go', 'bin', 'go')
    if os.path.isfile(userland_go):
        return userland_go
    found = shutil.which('go')
    if found:
        return found
    raise RuntimeError(
        'no Go toolchain found (checked $HOME/.local/go/bin/go and PATH); '
        'cannot build remote_ops binaries for this e2e test')


def _build_go_binaries(remote_ops_dir: str, bin_dir: str) -> tuple:
    """Build the two remote_ops binaries this pipeline needs, named to
    match what pipeline_remote_ops.launch.py resolves
    (remote_ops/bin/mock-backend, remote_ops/bin/remote-ops-agent).

    Always (re)builds rather than skipping when the files already exist:
    `go build` is fast and incremental via Go's own build cache, and always
    rebuilding avoids silently running a stale binary against changed Go
    source between test runs -- a real correctness risk for what this test
    is meant to prove.

    :returns: (mock_backend_path, remote_ops_agent_path)
    """
    go_bin = _resolve_go_toolchain()
    os.makedirs(bin_dir, exist_ok=True)

    targets = (
        ('mock-backend', './cmd/backend'),
        ('remote-ops-agent', './cmd/agent'),
    )
    built = {}
    for out_name, pkg in targets:
        out_path = os.path.join(bin_dir, out_name)
        result = subprocess.run(
            [go_bin, 'build', '-o', out_path, pkg],
            cwd=remote_ops_dir, capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError(
                f'go build failed for {pkg} -> {out_path} '
                f'(rc={result.returncode}):\n{result.stderr}')
        built[out_name] = out_path

    return built['mock-backend'], built['remote-ops-agent']


def generate_test_description():
    remote_ops_dir = _find_remote_ops_dir(__file__)
    mock_backend_bin, _agent_bin = _build_go_binaries(
        remote_ops_dir, os.path.join(remote_ops_dir, 'bin'))

    # Stashed onto the TestCase class (defined further down this module) so
    # the test method can find the same absolute binary path it just built,
    # to scan /proc for the resulting OS process below.
    TestRemoteOpsE2E.mock_backend_bin = mock_backend_bin

    # A unique-per-run UDS path avoids clashing with a leftover socket file
    # from a prior crashed run, and with any other instance of this
    # pipeline running concurrently on the same machine.
    uds_path = os.path.join(
        tempfile.gettempdir(), f'mrm_remote_ops_e2e_{uuid.uuid4().hex[:8]}.sock')

    launch_file = os.path.join(
        get_package_share_directory('mrm_bringup'), 'launch',
        'pipeline_remote_ops.launch.py')
    assert os.path.isfile(launch_file), f'pipeline launch file not found at {launch_file}'

    pipeline = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(launch_file),
        launch_arguments={'uds_path': uds_path}.items())

    return launch.LaunchDescription([
        pipeline,
        launch_testing.actions.ReadyToTest(),
    ])


class TestRemoteOpsE2E(unittest.TestCase):
    """Active test: runs while the real pipeline processes are alive."""

    # Set by generate_test_description() before this class's tests run.
    mock_backend_bin = None

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('e2e_remote_ops_test')
        self.mode_msgs = []
        self.node.create_subscription(
            AdsMode, '/ads_mode', lambda m: self.mode_msgs.append(m), 10)
        # Independent proof channel: /comms_heartbeat's seq is written by the
        # real bridge_node ONLY while it is actively forwarding fresh UDS
        # pulses (see bridge_node.py's _on_timer/FreshnessGate) -- so unlike
        # /ads_mode (which a broken chain can also produce, via
        # safety_monitor's own startup-grace false read), a rising seq here
        # can only originate from the real backend -> agent -> UDS -> bridge
        # chain actually running.
        self.heartbeat_msgs = []
        self.node.create_subscription(
            Heartbeat, '/comms_heartbeat', lambda m: self.heartbeat_msgs.append(m), 10)

    def tearDown(self):
        self.node.destroy_node()

    def _spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _wait_for_discovery(self, timeout=15.0):
        """Wait until /ads_mode (mode_manager) and /comms_heartbeat (the
        real bridge) both have a publisher registered.

        ReadyToTest() only guarantees the processes were launched, not that
        DDS discovery across 7 separate processes (2 Go, 5 ROS nodes) has
        completed, nor that the Go agent has even dialed the backend yet.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            if (self.node.count_publishers('/ads_mode') > 0
                    and self.node.count_publishers('/comms_heartbeat') > 0):
                return True
            self._spin(0.1)
        return False

    def _find_backend_pid(self, binary_path):
        """Scan /proc for a running process whose argv[0] is exactly
        binary_path.

        mock-backend is started deep inside the included
        pipeline_remote_ops.launch.py's own LaunchDescription, as a plain
        ExecuteProcess this test module has no direct Action-object handle
        to -- only the OS process it spawned is observable here. Matching
        on the exact absolute binary path (rather than a name substring)
        avoids any ambiguity with the remote-ops-agent binary or anything
        else running on the machine.
        """
        for entry in os.listdir('/proc'):
            if not entry.isdigit():
                continue
            try:
                with open(f'/proc/{entry}/cmdline', 'rb') as f:
                    argv = f.read().split(b'\x00')
            except OSError:
                continue  # process exited between listdir() and open()
            if argv and argv[0].decode(errors='replace') == binary_path:
                return int(entry)
        return None

    def _wait_for_backend_pid(self, binary_path, timeout=_BACKEND_PID_DISCOVERY_TIMEOUT_S):
        deadline = time.time() + timeout
        while time.time() < deadline:
            pid = self._find_backend_pid(binary_path)
            if pid is not None:
                return pid
            self._spin(0.1)
        return None

    def test_backend_kill_trips_comms_lost_to_mrm(self):
        discovered = self._wait_for_discovery()
        self.assertTrue(
            discovered,
            'pipeline nodes did not come up / match topics in time '
            '(mode_manager /ads_mode publisher or bridge /comms_heartbeat '
            'publisher never appeared)')

        backend_pid = self._wait_for_backend_pid(self.mock_backend_bin)
        self.assertIsNotNone(
            backend_pid,
            f'mock-backend process ({self.mock_backend_bin}) did not appear '
            f'in /proc within {_BACKEND_PID_DISCOVERY_TIMEOUT_S}s')

        # Settle: LiDAR healthy (synthetic, never dropped) and comms healthy
        # (real agent+backend+bridge chain delivering heartbeats) -> expect
        # NOMINAL.
        self._spin(_SETTLE_S)
        modes_before = [m.mode for m in self.mode_msgs]
        self.assertIn(
            AdsMode.NOMINAL, modes_before,
            f'pipeline never reported NOMINAL via the real remote-ops chain '
            f'(observed modes: {modes_before})')

        # Reviewer-required gate: prove the settle-window NOMINAL reading
        # above reflects REAL pulses having flowed through the entire real
        # chain (backend -> agent -> UDS -> bridge -> /comms_heartbeat), not
        # safety_monitor's own startup grace -- it seeds
        # last_comms_=now() at construction, so on a FULLY-BROKEN chain (zero
        # real heartbeats ever delivered) it would still read "healthy" for
        # its first comms.timeout_sec=0.5s and could latch MRM as late as
        # ~0.5s + 3-miss-debounce (~0.65s), which falls INSIDE this
        # _SETTLE_S=1.2s window -- so both of the following would catch that
        # false-pass even if the NOMINAL assertion above did not.
        #
        # Snapshotted here (before the kill) so post-kill silence on
        # /comms_heartbeat (the bridge stops publishing once the pulse goes
        # stale) cannot affect this settle-window-only proof.
        heartbeat_seqs_during_settle = [m.seq for m in self.heartbeat_msgs]
        self.assertTrue(
            len(heartbeat_seqs_during_settle) >= 2,
            f'received fewer than 2 /comms_heartbeat messages during the '
            f'{_SETTLE_S}s settle window (observed: '
            f'{heartbeat_seqs_during_settle}) -- cannot prove real pulses '
            f'flowed backend -> agent -> UDS -> bridge')
        seq_advance = heartbeat_seqs_during_settle[-1] - heartbeat_seqs_during_settle[0]
        self.assertGreaterEqual(
            seq_advance, _MIN_HEARTBEAT_SEQ_ADVANCE_DURING_SETTLE,
            f'/comms_heartbeat seq only advanced by {seq_advance} during '
            f'the {_SETTLE_S}s settle window (observed seqs: '
            f'{heartbeat_seqs_during_settle}), expected >= '
            f'{_MIN_HEARTBEAT_SEQ_ADVANCE_DURING_SETTLE} at '
            f'publish_rate_hz=20 -- the real backend/agent/bridge chain is '
            f'not actually delivering heartbeats')
        self.assertNotIn(
            AdsMode.MRM, modes_before,
            f'pipeline reported MRM during the settle window, before the '
            f'backend was even killed (observed modes: {modes_before}) -- '
            f'a broken real chain would latch MRM by ~0.65s via '
            f"safety_monitor's own startup-grace false read, which falls "
            f'inside this {_SETTLE_S}s window')

        # Isolate the post-kill observation window.
        self.mode_msgs.clear()

        os.kill(backend_pid, signal.SIGKILL)

        self._spin(_POST_KILL_DEADLINE_S)
        modes_after = [m.mode for m in self.mode_msgs]
        self.assertIn(
            AdsMode.MRM, modes_after,
            f'pipeline never reported MRM within {_POST_KILL_DEADLINE_S}s of '
            f'killing mock-backend (observed modes: {modes_after}) -- '
            f'comms-loss was not detected through the real agent/bridge chain')

        mrm_msgs = [m for m in self.mode_msgs if m.mode == AdsMode.MRM]
        self.assertEqual(
            mrm_msgs[0].fault_class, AdsMode.FC_COMMS,
            f'MRM was reported but attributed to fault_class '
            f'{mrm_msgs[0].fault_class}, expected FC_COMMS '
            f'({AdsMode.FC_COMMS}) -- LiDAR must stay healthy in this '
            f'scenario so comms is the only possible fault source')


@launch_testing.post_shutdown_test()
class TestRemoteOpsProcessExit(unittest.TestCase):
    """Runs after all pipeline processes have been shut down.

    mock-backend was intentionally SIGKILLed mid-test -- that IS the
    scenario under test -- so it is excluded from the clean-exit check.
    Every other process (the Go agent, which sees its SIGTERM via
    signal.NotifyContext and returns cleanly, and every ROS node) must
    still have shut down with exit code 0 via the launch system's normal
    shutdown sequence.
    """

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            # launch appends a disambiguating '-N' suffix to process_name
            # (e.g. 'mock-backend-1'), hence startswith rather than ==.
            if info.process_name.startswith('mock-backend'):
                continue
            self.assertEqual(
                info.returncode, 0,
                f"process '{info.process_name}' exited with code "
                f'{info.returncode}, expected a clean shutdown (0)')
