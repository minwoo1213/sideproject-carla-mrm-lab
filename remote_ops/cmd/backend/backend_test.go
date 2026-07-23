package main

import (
	"context"
	"encoding/json"
	"errors"
	"net"
	"testing"
	"time"

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/rpc"
	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/transport"
)

// testCallTimeout bounds every Conn.Call a test makes against the
// in-process backend; it is generous relative to the short heartbeat/lease
// values the tests configure, so a genuine bug (not scheduling jitter)
// is what trips it.
const testCallTimeout = 2 * time.Second

// startTestBackend starts the real backend (run) in-process on an
// ephemeral 127.0.0.1 port and returns its bound address. It registers a
// t.Cleanup that cancels run's context and requires run to return within
// a bounded window, which both proves clean shutdown and guards against a
// leaked serve/handleConn goroutine going unnoticed.
func startTestBackend(t *testing.T, cfg Config) string {
	t.Helper()

	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("listen: %v", err)
	}
	addr := ln.Addr().String()

	ctx, cancel := context.WithCancel(context.Background())
	runDone := make(chan error, 1)
	go func() { runDone <- run(ctx, ln, cfg, t.Logf) }()

	t.Cleanup(func() {
		cancel()
		select {
		case err := <-runDone:
			if err != nil && !errors.Is(err, context.Canceled) {
				t.Errorf("run() returned unexpected error on shutdown: %v", err)
			}
		case <-time.After(2 * time.Second):
			t.Error("backend did not shut down after context cancellation (possible goroutine leak)")
		}
	})

	return addr
}

// TestBackend_RegisterHeartbeatAndUnknownSession is the Task 4 TDD
// baseline: it covers the register -> ack -> unknown-session error path
// end to end through the real backend and the internal/transport client
// framing, without reimplementing any wire-level parsing in the test
// itself.
func TestBackend_RegisterHeartbeatAndUnknownSession(t *testing.T) {
	cfg := Config{HeartbeatMs: 100, LeaseMs: 300}
	addr := startTestBackend(t, cfg)

	conn, err := transport.Dial(addr, testCallTimeout)
	if err != nil {
		t.Fatalf("dial %s: %v", addr, err)
	}
	t.Cleanup(func() { conn.Close() })

	// (a) agent.register returns a non-empty session_id plus the
	// configured heartbeat_period_ms/lease_ms.
	registerResult, err := conn.Call(rpc.MethodRegister, nil, time.Now().Add(testCallTimeout))
	if err != nil {
		t.Fatalf("register Call() error = %v; want nil", err)
	}
	var rr rpc.RegisterResult
	if err := json.Unmarshal(registerResult, &rr); err != nil {
		t.Fatalf("unmarshal register result: %v", err)
	}
	if rr.SessionID == "" {
		t.Error("RegisterResult.SessionID is empty; want non-empty")
	}
	if rr.HeartbeatPeriodMs != 100 {
		t.Errorf("HeartbeatPeriodMs = %d; want 100", rr.HeartbeatPeriodMs)
	}
	if rr.LeaseMs != 300 {
		t.Errorf("LeaseMs = %d; want 300", rr.LeaseMs)
	}

	// (b) agent.heartbeat with the freshly registered session_id acks the
	// given seq.
	heartbeatResult, err := conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: rr.SessionID, Seq: 1}, time.Now().Add(testCallTimeout))
	if err != nil {
		t.Fatalf("heartbeat Call() error = %v; want nil", err)
	}
	var hr rpc.HeartbeatResult
	if err := json.Unmarshal(heartbeatResult, &hr); err != nil {
		t.Fatalf("unmarshal heartbeat result: %v", err)
	}
	if hr.AckSeq != 1 {
		t.Errorf("AckSeq = %d; want 1", hr.AckSeq)
	}

	// (c) agent.heartbeat with an unknown session_id returns a JSON-RPC
	// Error rather than a result.
	_, err = conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: "bogus-session-id", Seq: 1}, time.Now().Add(testCallTimeout))
	if err == nil {
		t.Fatal("heartbeat with unknown session_id: Call() error = nil; want non-nil")
	}
	var rpcErr *rpc.Error
	if !errors.As(err, &rpcErr) {
		t.Fatalf("error type = %T; want *rpc.Error", err)
	}
	if rpcErr.Code == 0 {
		t.Error("rpc.Error.Code = 0; want a non-zero JSON-RPC error code")
	}
}

// TestBackend_Telemetry_AcceptsAndReturnsEmptyResult asserts
// agent.telemetry is accepted unconditionally and replies with an empty
// (but well-formed, decodable) result.
func TestBackend_Telemetry_AcceptsAndReturnsEmptyResult(t *testing.T) {
	cfg := Config{HeartbeatMs: 100, LeaseMs: 300}
	addr := startTestBackend(t, cfg)

	conn, err := transport.Dial(addr, testCallTimeout)
	if err != nil {
		t.Fatalf("dial %s: %v", addr, err)
	}
	t.Cleanup(func() { conn.Close() })

	registerResult, err := conn.Call(rpc.MethodRegister, nil, time.Now().Add(testCallTimeout))
	if err != nil {
		t.Fatalf("register Call() error = %v; want nil", err)
	}
	var rr rpc.RegisterResult
	if err := json.Unmarshal(registerResult, &rr); err != nil {
		t.Fatalf("unmarshal register result: %v", err)
	}

	params := rpc.TelemetryParams{SessionID: rr.SessionID, Seq: 1, Data: json.RawMessage(`{"speed_mps":1.5}`)}
	result, err := conn.Call(rpc.MethodTelemetry, params, time.Now().Add(testCallTimeout))
	if err != nil {
		t.Fatalf("telemetry Call() error = %v; want nil", err)
	}
	var tr rpc.TelemetryResult
	if err := json.Unmarshal(result, &tr); err != nil {
		t.Fatalf("unmarshal telemetry result: %v", err)
	}
}

// TestBackend_Heartbeat_RejectsAfterLeaseExpires asserts the session
// lease is enforced: once more than lease_ms elapses since the last
// heartbeat/register, a subsequent heartbeat against that session_id is
// refused with a JSON-RPC error rather than acked.
func TestBackend_Heartbeat_RejectsAfterLeaseExpires(t *testing.T) {
	const leaseMs = 40
	cfg := Config{HeartbeatMs: 20, LeaseMs: leaseMs}
	addr := startTestBackend(t, cfg)

	conn, err := transport.Dial(addr, testCallTimeout)
	if err != nil {
		t.Fatalf("dial %s: %v", addr, err)
	}
	t.Cleanup(func() { conn.Close() })

	registerResult, err := conn.Call(rpc.MethodRegister, nil, time.Now().Add(testCallTimeout))
	if err != nil {
		t.Fatalf("register Call() error = %v; want nil", err)
	}
	var rr rpc.RegisterResult
	if err := json.Unmarshal(registerResult, &rr); err != nil {
		t.Fatalf("unmarshal register result: %v", err)
	}

	// Let the lease lapse with no heartbeat in between (well past leaseMs,
	// generous margin against scheduling jitter).
	time.Sleep(leaseMs * 5 * time.Millisecond)

	_, err = conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: rr.SessionID, Seq: 1}, time.Now().Add(testCallTimeout))
	if err == nil {
		t.Fatal("heartbeat after lease expiry: Call() error = nil; want non-nil")
	}
	var rpcErr *rpc.Error
	if !errors.As(err, &rpcErr) {
		t.Fatalf("error type = %T; want *rpc.Error", err)
	}
}
