package transport

import (
	"bufio"
	"encoding/json"
	"net"
	"testing"
	"time"

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/rpc"
)

// TestConn_CallRoundTrip asserts Call writes a well-formed request line and
// correctly correlates the matching Response by id, returning its Result.
func TestConn_CallRoundTrip(t *testing.T) {
	client, server := net.Pipe()
	t.Cleanup(func() { client.Close(); server.Close() })

	go func() {
		r := bufio.NewReader(server)
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		var req rpc.Request
		if err := json.Unmarshal([]byte(line), &req); err != nil {
			return
		}
		if req.Method != rpc.MethodHeartbeat {
			return
		}
		result, _ := json.Marshal(rpc.HeartbeatResult{AckSeq: 42})
		resp := rpc.Response{JSONRPC: "2.0", ID: req.ID, Result: result}
		data, _ := json.Marshal(resp)
		data = append(data, '\n')
		_, _ = server.Write(data)
	}()

	conn := NewConn(client)
	result, err := conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: "s1", Seq: 42}, time.Now().Add(2*time.Second))
	if err != nil {
		t.Fatalf("Call() error = %v; want nil", err)
	}

	var hr rpc.HeartbeatResult
	if err := json.Unmarshal(result, &hr); err != nil {
		t.Fatalf("unmarshal result: %v", err)
	}
	if hr.AckSeq != 42 {
		t.Errorf("AckSeq = %d; want 42", hr.AckSeq)
	}
}

// TestConn_CallTimeout asserts that when the peer never replies, Call
// returns within its deadline with a timeout error IsTimeout recognizes,
// rather than hanging forever.
func TestConn_CallTimeout(t *testing.T) {
	client, server := net.Pipe()
	t.Cleanup(func() { client.Close(); server.Close() })

	// The "server" side reads the request (so the write half of Call
	// doesn't itself block) but deliberately never responds.
	go func() {
		r := bufio.NewReader(server)
		_, _ = r.ReadString('\n')
	}()

	conn := NewConn(client)
	start := time.Now()
	_, err := conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: "s1", Seq: 1}, time.Now().Add(50*time.Millisecond))
	elapsed := time.Since(start)

	if err == nil {
		t.Fatal("Call() error = nil; want a timeout error")
	}
	if !IsTimeout(err) {
		t.Errorf("IsTimeout(%v) = false; want true", err)
	}
	if elapsed > time.Second {
		t.Errorf("Call() took %v to time out; want close to the 50ms deadline", elapsed)
	}
}

// TestConn_CallForwardsNotification asserts that a remote.command
// notification (a message with a method but whose id never matches an
// outstanding Call) interleaved before the real response is forwarded to
// Notifications() rather than satisfying (or breaking) the Call.
func TestConn_CallForwardsNotification(t *testing.T) {
	client, server := net.Pipe()
	t.Cleanup(func() { client.Close(); server.Close() })

	go func() {
		r := bufio.NewReader(server)
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		var req rpc.Request
		if err := json.Unmarshal([]byte(line), &req); err != nil {
			return
		}

		// Send an unrelated notification first (no matching Call id).
		notif := rpc.Request{JSONRPC: "2.0", Method: rpc.MethodRemoteCommand, Params: json.RawMessage(`{"cmd":"stop"}`)}
		data, _ := json.Marshal(notif)
		data = append(data, '\n')
		_, _ = server.Write(data)

		// Then the real response.
		result, _ := json.Marshal(rpc.RegisterResult{SessionID: "sess-1", HeartbeatPeriodMs: 100, LeaseMs: 300})
		resp := rpc.Response{JSONRPC: "2.0", ID: req.ID, Result: result}
		respData, _ := json.Marshal(resp)
		respData = append(respData, '\n')
		_, _ = server.Write(respData)
	}()

	conn := NewConn(client)
	result, err := conn.Call(rpc.MethodRegister, nil, time.Now().Add(2*time.Second))
	if err != nil {
		t.Fatalf("Call() error = %v; want nil", err)
	}

	var rr rpc.RegisterResult
	if err := json.Unmarshal(result, &rr); err != nil {
		t.Fatalf("unmarshal result: %v", err)
	}
	if rr.SessionID != "sess-1" {
		t.Errorf("SessionID = %q; want %q", rr.SessionID, "sess-1")
	}

	select {
	case n := <-conn.Notifications():
		if n.Method != rpc.MethodRemoteCommand {
			t.Errorf("notification Method = %q; want %q", n.Method, rpc.MethodRemoteCommand)
		}
	case <-time.After(time.Second):
		t.Fatal("expected notification was not forwarded to Notifications()")
	}
}

// TestReadRequestWriteResponse asserts the server-side framing helpers
// (used by cmd/backend) are wire-compatible with Conn's own client-side
// framing: a request written by Call is read correctly by ReadRequest, and
// the Response written back by WriteResponse round-trips through Call.
func TestReadRequestWriteResponse(t *testing.T) {
	client, server := net.Pipe()
	t.Cleanup(func() { client.Close(); server.Close() })

	go func() {
		r := bufio.NewReader(server)
		req, err := ReadRequest(r)
		if err != nil {
			return
		}
		if req.Method != rpc.MethodHeartbeat {
			return
		}
		result, _ := json.Marshal(rpc.HeartbeatResult{AckSeq: 7})
		_ = WriteResponse(server, rpc.Response{JSONRPC: "2.0", ID: req.ID, Result: result})
	}()

	conn := NewConn(client)
	result, err := conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: "s1", Seq: 7}, time.Now().Add(2*time.Second))
	if err != nil {
		t.Fatalf("Call() error = %v; want nil", err)
	}

	var hr rpc.HeartbeatResult
	if err := json.Unmarshal(result, &hr); err != nil {
		t.Fatalf("unmarshal result: %v", err)
	}
	if hr.AckSeq != 7 {
		t.Errorf("AckSeq = %d; want 7", hr.AckSeq)
	}
}

// TestWriteNotification asserts a notification written by WriteNotification
// (no id, e.g. how cmd/backend's optional remote.command feature talks to
// a real agent Conn) is forwarded to Conn.Notifications() rather than
// mistaken for a response to some pending Call.
//
// Per Conn's documented single-goroutine contract, nothing reads off the
// wire except as a side effect of an in-flight Call (there is no
// standalone background reader), so -- exactly like
// TestConn_CallForwardsNotification -- this drives the notification
// through an active Call's read loop rather than expecting it to arrive
// on Notifications() on its own.
func TestWriteNotification(t *testing.T) {
	client, server := net.Pipe()
	t.Cleanup(func() { client.Close(); server.Close() })

	go func() {
		r := bufio.NewReader(server)
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		var req rpc.Request
		if err := json.Unmarshal([]byte(line), &req); err != nil {
			return
		}

		// Notification first (no matching Call id), then the real
		// response, matching how cmd/backend's sendCommandLoop can
		// interleave a remote.command notification with heartbeat acks.
		_ = WriteNotification(server, rpc.MethodRemoteCommand, rpc.RemoteCommand{Cmd: "stop"})

		result, _ := json.Marshal(rpc.HeartbeatResult{AckSeq: 1})
		_ = WriteResponse(server, rpc.Response{JSONRPC: "2.0", ID: req.ID, Result: result})
	}()

	conn := NewConn(client)
	if _, err := conn.Call(rpc.MethodHeartbeat, rpc.HeartbeatParams{SessionID: "s1", Seq: 1}, time.Now().Add(2*time.Second)); err != nil {
		t.Fatalf("Call() error = %v; want nil", err)
	}

	select {
	case n := <-conn.Notifications():
		if n.Method != rpc.MethodRemoteCommand {
			t.Errorf("notification Method = %q; want %q", n.Method, rpc.MethodRemoteCommand)
		}
	case <-time.After(2 * time.Second):
		t.Fatal("expected notification was not forwarded to Notifications()")
	}
}
