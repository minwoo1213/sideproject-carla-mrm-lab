// Command remote-ops-agent is the Remote Ops Agent (M2, Layer 3): it dials
// a backend over JSON-RPC 2.0/TCP, registers, heartbeats on a fixed
// cadence, drives the fail-safe connection state machine
// (internal/session) with the results, and -- only while that state
// machine considers the session Connected -- emits an NDJSON "alive" pulse
// on a Unix domain socket for the Python bridge (a later task) to forward
// into the ROS2 safety pipeline. Every failure path (dial, register,
// heartbeat timeout, connection loss) leads to a non-Connected state,
// which means silence: no pulse is ever emitted unless the agent is
// genuinely, currently Connected.
//
// Configuration is CLI flags only (stdlib flag package, no YAML parsing in
// Go); config/remote_ops.yaml documents the canonical values a Python
// launch layer (Task 6) reads and forwards as flags.
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"log"
	"net"
	"os"
	"os/signal"
	"sync"
	"syscall"
	"time"

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/session"
)

// dialTimeout bounds a single TCP connect attempt to the backend. It is
// independent of --lease-ms (which bounds waiting for a register/heartbeat
// reply on an already-established connection).
const dialTimeout = 2 * time.Second

// pulseWriteTimeout bounds how long a single alive-pulse write to one UDS
// client may block, so a stalled/misbehaving bridge client can never stall
// the agent's heartbeat loop.
const pulseWriteTimeout = 50 * time.Millisecond

func main() {
	backendAddr := flag.String("backend-addr", "", "backend host:port to dial (required)")
	udsPath := flag.String("uds-path", "/tmp/mrm_remote_ops.sock", "path of the UDS alive-pulse socket to listen on")
	heartbeatMs := flag.Int("heartbeat-ms", 100, "heartbeat interval in milliseconds")
	leaseMs := flag.Int("lease-ms", 300, "heartbeat/register ack lease (timeout) in milliseconds")
	baseBackoffMs := flag.Int("base-backoff-ms", 200, "base reconnect backoff in milliseconds")
	maxBackoffMs := flag.Int("max-backoff-ms", 2000, "max reconnect backoff in milliseconds")
	flag.Parse()

	if *backendAddr == "" {
		fmt.Fprintln(os.Stderr, "remote-ops-agent: --backend-addr is required")
		flag.Usage()
		os.Exit(2)
	}

	cfg := Config{
		BackendAddr:     *backendAddr,
		UDSPath:         *udsPath,
		HeartbeatPeriod: time.Duration(*heartbeatMs) * time.Millisecond,
		Lease:           time.Duration(*leaseMs) * time.Millisecond,
		BaseBackoff:     time.Duration(*baseBackoffMs) * time.Millisecond,
		MaxBackoff:      time.Duration(*maxBackoffMs) * time.Millisecond,
	}

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	err := run(ctx, cfg, log.Printf)
	if err != nil && !errors.Is(err, context.Canceled) {
		log.Fatalf("remote-ops-agent: %v", err)
	}
}

// Config holds the runtime parameters for the agent's orchestration loop,
// populated from CLI flags in main.
type Config struct {
	BackendAddr     string
	UDSPath         string
	HeartbeatPeriod time.Duration
	Lease           time.Duration
	BaseBackoff     time.Duration
	MaxBackoff      time.Duration
}

// alivePulse is the NDJSON line the agent writes to every connected UDS
// client at each heartbeat tick while (and only while) it is Connected.
type alivePulse struct {
	Type string `json:"type"`
	Seq  uint64 `json:"seq"`
	TsNs int64  `json:"ts_ns"`
}

// run wires up the UDS alive-pulse listener and the orchestration event
// loop, and blocks until ctx is canceled or a fatal setup error occurs. It
// is the seam the integration test drives directly (in-process), and the
// only thing main calls.
func run(ctx context.Context, cfg Config, logf func(format string, args ...any)) error {
	if logf == nil {
		logf = func(string, ...any) {}
	}

	if err := os.Remove(cfg.UDSPath); err != nil && !os.IsNotExist(err) {
		return fmt.Errorf("agent: remove stale uds socket %s: %w", cfg.UDSPath, err)
	}
	ln, err := net.Listen("unix", cfg.UDSPath)
	if err != nil {
		return fmt.Errorf("agent: listen uds %s: %w", cfg.UDSPath, err)
	}

	pulses := newPulseServer(ln)

	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		pulses.acceptLoop(logf)
	}()

	o := &orchestrator{
		cfg:    cfg,
		sm:     session.New(session.Config{BaseBackoff: cfg.BaseBackoff, MaxBackoff: cfg.MaxBackoff}),
		pulses: pulses,
		logf:   logf,
	}
	loopErr := o.runLoop(ctx)

	pulses.Close()
	wg.Wait()

	return loopErr
}
