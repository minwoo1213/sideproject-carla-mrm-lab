package rpc

import (
	"encoding/json"
	"strings"
	"testing"
)

// TestRequestMarshal_Register asserts that a Request with the register
// method marshals to the exact JSON-RPC 2.0 envelope shape expected by
// the backend, using the field names dictated by the JSON struct tags.
func TestRequestMarshal_Register(t *testing.T) {
	req := Request{JSONRPC: "2.0", ID: 1, Method: MethodRegister}

	data, err := json.Marshal(req)
	if err != nil {
		t.Fatalf("marshal Request: %v", err)
	}

	got := string(data)
	for _, want := range []string{`"jsonrpc":"2.0"`, `"id":1`, `"method":"agent.register"`} {
		if !strings.Contains(got, want) {
			t.Errorf("Request JSON = %s; want it to contain %s", got, want)
		}
	}
}

// TestHeartbeatResultRoundTrip round-trips a HeartbeatResult through
// marshal -> unmarshal and asserts AckSeq survives intact.
func TestHeartbeatResultRoundTrip(t *testing.T) {
	want := HeartbeatResult{AckSeq: 7}

	data, err := json.Marshal(want)
	if err != nil {
		t.Fatalf("marshal HeartbeatResult: %v", err)
	}
	if !strings.Contains(string(data), `"ack_seq":7`) {
		t.Errorf("HeartbeatResult JSON = %s; want it to contain \"ack_seq\":7", data)
	}

	var got HeartbeatResult
	if err := json.Unmarshal(data, &got); err != nil {
		t.Fatalf("unmarshal HeartbeatResult: %v", err)
	}
	if got.AckSeq != want.AckSeq {
		t.Errorf("AckSeq = %d; want %d", got.AckSeq, want.AckSeq)
	}
}

// TestHeartbeatParamsRoundTrip round-trips a HeartbeatParams through
// marshal -> unmarshal and asserts SessionID and Seq survive intact.
func TestHeartbeatParamsRoundTrip(t *testing.T) {
	want := HeartbeatParams{SessionID: "s1", Seq: 3}

	data, err := json.Marshal(want)
	if err != nil {
		t.Fatalf("marshal HeartbeatParams: %v", err)
	}

	var got HeartbeatParams
	if err := json.Unmarshal(data, &got); err != nil {
		t.Fatalf("unmarshal HeartbeatParams: %v", err)
	}
	if got.SessionID != want.SessionID {
		t.Errorf("SessionID = %q; want %q", got.SessionID, want.SessionID)
	}
	if got.Seq != want.Seq {
		t.Errorf("Seq = %d; want %d", got.Seq, want.Seq)
	}
}

// TestResponseRoundTrip_RegisterResult round-trips a Response carrying a
// RegisterResult in its Result field (json.RawMessage), verifying the
// generic envelope stays agnostic of the typed payload it carries.
func TestResponseRoundTrip_RegisterResult(t *testing.T) {
	result := RegisterResult{SessionID: "sess-abc", HeartbeatPeriodMs: 500, LeaseMs: 5000}
	resultJSON, err := json.Marshal(result)
	if err != nil {
		t.Fatalf("marshal RegisterResult: %v", err)
	}

	resp := Response{JSONRPC: "2.0", ID: 1, Result: resultJSON}
	data, err := json.Marshal(resp)
	if err != nil {
		t.Fatalf("marshal Response: %v", err)
	}

	var gotResp Response
	if err := json.Unmarshal(data, &gotResp); err != nil {
		t.Fatalf("unmarshal Response: %v", err)
	}

	var gotResult RegisterResult
	if err := json.Unmarshal(gotResp.Result, &gotResult); err != nil {
		t.Fatalf("unmarshal RegisterResult from Response.Result: %v", err)
	}
	if gotResult != result {
		t.Errorf("RegisterResult = %+v; want %+v", gotResult, result)
	}
}

// TestResponseError_Marshal asserts that an error Response carries the
// JSON-RPC 2.0 error{code,message} shape.
func TestResponseError_Marshal(t *testing.T) {
	resp := Response{JSONRPC: "2.0", ID: 2, Error: &Error{Code: -32601, Message: "method not found"}}

	data, err := json.Marshal(resp)
	if err != nil {
		t.Fatalf("marshal Response: %v", err)
	}
	for _, want := range []string{`"code":-32601`, `"message":"method not found"`} {
		if !strings.Contains(string(data), want) {
			t.Errorf("Response JSON = %s; want it to contain %s", data, want)
		}
	}
}

// TestRemoteCommandRoundTrip round-trips a RemoteCommand notification
// payload, verifying Args stays a raw, unparsed JSON blob.
func TestRemoteCommandRoundTrip(t *testing.T) {
	want := RemoteCommand{Cmd: "stop", Args: json.RawMessage(`{"reason":"operator"}`)}

	data, err := json.Marshal(want)
	if err != nil {
		t.Fatalf("marshal RemoteCommand: %v", err)
	}

	var got RemoteCommand
	if err := json.Unmarshal(data, &got); err != nil {
		t.Fatalf("unmarshal RemoteCommand: %v", err)
	}
	if got.Cmd != want.Cmd {
		t.Errorf("Cmd = %q; want %q", got.Cmd, want.Cmd)
	}
	if string(got.Args) != string(want.Args) {
		t.Errorf("Args = %s; want %s", got.Args, want.Args)
	}
}

// TestMethodConstants pins the exact JSON-RPC method-name strings so
// accidental renames are caught immediately.
func TestMethodConstants(t *testing.T) {
	cases := map[string]string{
		MethodRegister:      "agent.register",
		MethodHeartbeat:     "agent.heartbeat",
		MethodTelemetry:     "agent.telemetry",
		MethodRemoteCommand: "remote.command",
		MethodCommandAck:    "agent.commandAck",
	}
	for got, want := range cases {
		if got != want {
			t.Errorf("method constant = %q; want %q", got, want)
		}
	}
}
