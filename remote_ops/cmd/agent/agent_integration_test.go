package main

import (
	"bufio"
	"context"
	"encoding/json"
	"net"
	"os"
	"path/filepath"
	"testing"
	"time"

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/rpc"
)

// fakeBackend is a minimal in-process JSON-RPC 2.0 newline-TCP server. It
// accepts exactly one connection, acks agent.register, acks the first
// ackHeartbeats agent.heartbeat calls, and then goes silent -- it keeps the
// socket open but stops writing any further responses -- simulating a
// backend that has died mid-session without a clean disconnect.
type fakeBackend struct {
	ln            net.Listener
	ackHeartbeats int
}

func startFakeBackend(t *testing.T, ackHeartbeats int) string {
	t.Helper()

	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatalf("fake backend listen: %v", err)
	}
	t.Cleanup(func() { ln.Close() })

	fb := &fakeBackend{ln: ln, ackHeartbeats: ackHeartbeats}
	go fb.serve()

	return ln.Addr().String()
}

func (fb *fakeBackend) serve() {
	conn, err := fb.ln.Accept()
	if err != nil {
		return // listener closed by test cleanup; nothing to serve
	}
	defer conn.Close()

	r := bufio.NewReader(conn)
	acked := 0
	for {
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}

		var req rpc.Request
		if err := json.Unmarshal([]byte(line), &req); err != nil {
			return
		}

		switch req.Method {
		case rpc.MethodRegister:
			result, _ := json.Marshal(rpc.RegisterResult{
				SessionID:         "test-session",
				HeartbeatPeriodMs: 100,
				LeaseMs:           300,
			})
			writeFakeResponse(conn, req.ID, result)

		case rpc.MethodHeartbeat:
			if acked >= fb.ackHeartbeats {
				// Simulate death: stop acking, but keep the socket open
				// (do not close/return) so the agent must detect this via
				// a heartbeat-ack timeout, not a connection error.
				continue
			}
			acked++
			var params rpc.HeartbeatParams
			_ = json.Unmarshal(req.Params, &params)
			result, _ := json.Marshal(rpc.HeartbeatResult{AckSeq: params.Seq})
			writeFakeResponse(conn, req.ID, result)
		}
	}
}

func writeFakeResponse(conn net.Conn, id int64, result json.RawMessage) {
	resp := rpc.Response{JSONRPC: "2.0", ID: id, Result: result}
	data, err := json.Marshal(resp)
	if err != nil {
		return
	}
	data = append(data, '\n')
	_, _ = conn.Write(data)
}

// waitForFile polls for path to exist within timeout, failing the test
// otherwise. Used to wait for the agent's UDS listener to come up before a
// test dials it as a client.
func waitForFile(t *testing.T, path string, timeout time.Duration) {
	t.Helper()
	deadline := time.Now().Add(timeout)
	for time.Now().Before(deadline) {
		if _, err := os.Stat(path); err == nil {
			return
		}
		time.Sleep(5 * time.Millisecond)
	}
	t.Fatalf("path %s did not appear within %v", path, timeout)
}

// readPulses reads NDJSON alive-pulse lines from c and pushes decoded
// values onto out until a read error occurs (e.g. c is closed). The send
// to out is non-blocking so a full/undrained channel can never leave this
// goroutine blocked forever (which would otherwise be a goroutine leak).
func readPulses(c net.Conn, out chan<- alivePulse) {
	r := bufio.NewReader(c)
	for {
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		var p alivePulse
		if err := json.Unmarshal([]byte(line), &p); err != nil {
			continue
		}
		select {
		case out <- p:
		default:
		}
	}
}

// TestAgent_AlivePulses_StartAndStopWithinLeaseMargin is the integration
// test for Task 3: it runs the real agent orchestration loop (run) against
// a fake backend that acks a few heartbeats and then goes silent, and
// asserts (a) alive pulses appear on the UDS while the backend is acking,
// and (b) pulses stop within lease+margin after the backend goes silent --
// the fail-safe property that must hold for the whole M2 pipeline.
func TestAgent_AlivePulses_StartAndStopWithinLeaseMargin(t *testing.T) {
	const ackHeartbeats = 3

	backendAddr := startFakeBackend(t, ackHeartbeats)
	udsPath := filepath.Join(t.TempDir(), "agent.sock")

	cfg := Config{
		BackendAddr:     backendAddr,
		UDSPath:         udsPath,
		HeartbeatPeriod: 20 * time.Millisecond,
		Lease:           60 * time.Millisecond,
		BaseBackoff:     20 * time.Millisecond,
		MaxBackoff:      200 * time.Millisecond,
	}

	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()

	runDone := make(chan error, 1)
	go func() { runDone <- run(ctx, cfg, t.Logf) }()

	waitForFile(t, udsPath, time.Second)

	udsConn, err := net.Dial("unix", udsPath)
	if err != nil {
		t.Fatalf("dial uds %s: %v", udsPath, err)
	}
	defer udsConn.Close()

	pulses := make(chan alivePulse, 64)
	go readPulses(udsConn, pulses)

	// (a) Alive pulses must arrive while the backend is acking.
	select {
	case p := <-pulses:
		if p.Type != "alive" {
			t.Fatalf("first pulse Type = %q; want %q", p.Type, "alive")
		}
	case <-time.After(500 * time.Millisecond):
		t.Fatal("no alive pulse received while the fake backend was acking heartbeats")
	}

	// (b) Pulses must stop within lease+margin once the backend goes
	// silent. Drain whatever pulses were already in flight (sent before
	// the backend died), then require sustained silence.
	drainDeadline := time.Now().Add(cfg.Lease + 300*time.Millisecond)
	for time.Now().Before(drainDeadline) {
		select {
		case <-pulses:
			continue
		case <-time.After(20 * time.Millisecond):
		}
	}

	select {
	case p := <-pulses:
		t.Fatalf("received alive pulse %+v after the fake backend went silent (pulses did not stop)", p)
	case <-time.After(300 * time.Millisecond):
		// Silence confirmed: no pulse arrived in this window.
	}

	cancel()
	select {
	case err := <-runDone:
		if err != nil && err != context.Canceled {
			t.Fatalf("run() returned unexpected error: %v", err)
		}
	case <-time.After(2 * time.Second):
		t.Fatal("agent did not shut down after context cancellation (possible goroutine leak)")
	}
}
