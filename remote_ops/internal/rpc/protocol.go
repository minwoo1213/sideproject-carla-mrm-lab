// Package rpc defines the JSON-RPC 2.0 envelope and the typed
// params/result payloads exchanged between the Remote Ops Agent and the
// mock backend over newline-delimited TCP.
//
// This package is intentionally stdlib-only and must never import ROS2
// packages: it is the shared wire contract used by both sides of the
// connection (Task 3's agent and Task 4's backend), so it stays generic
// and transport-agnostic.
package rpc

import "encoding/json"

// Method names for the JSON-RPC 2.0 calls exchanged between agent and
// backend. Requests flow agent -> backend (register, heartbeat,
// telemetry, commandAck); remote.command is a backend -> agent
// notification.
const (
	// MethodRegister registers a new agent session with the backend.
	MethodRegister = "agent.register"
	// MethodHeartbeat keeps an agent session alive.
	MethodHeartbeat = "agent.heartbeat"
	// MethodTelemetry pushes telemetry data from the agent to the backend.
	MethodTelemetry = "agent.telemetry"
	// MethodRemoteCommand is sent by the backend to the agent as a
	// notification (no response expected) carrying a remote command.
	MethodRemoteCommand = "remote.command"
	// MethodCommandAck is sent by the agent to acknowledge a remote
	// command it received via MethodRemoteCommand.
	MethodCommandAck = "agent.commandAck"
)

// Request is the JSON-RPC 2.0 request/notification envelope. Params
// carries the method-specific payload as raw JSON so callers can decode
// it into the typed struct matching Method (e.g. HeartbeatParams).
//
// ID is omitted from the wire encoding when zero, which is how a
// notification (a request with no reply expected, e.g.
// MethodRemoteCommand) is represented. Callers that need a real request
// must therefore use IDs starting at 1.
type Request struct {
	JSONRPC string          `json:"jsonrpc"`
	ID      int64           `json:"id,omitempty"`
	Method  string          `json:"method"`
	Params  json.RawMessage `json:"params,omitempty"`
}

// Response is the JSON-RPC 2.0 response envelope. Exactly one of Result
// or Error should be set by callers constructing a Response; Result
// carries the method-specific payload as raw JSON so callers can decode
// it into the typed struct matching the originating request's method
// (e.g. RegisterResult).
type Response struct {
	JSONRPC string          `json:"jsonrpc"`
	ID      int64           `json:"id,omitempty"`
	Result  json.RawMessage `json:"result,omitempty"`
	Error   *Error          `json:"error,omitempty"`
}

// Error is the JSON-RPC 2.0 error object.
type Error struct {
	Code    int    `json:"code"`
	Message string `json:"message"`
}

func (e *Error) Error() string {
	return e.Message
}

// RegisterResult is the result payload for MethodRegister.
type RegisterResult struct {
	SessionID         string `json:"session_id"`
	HeartbeatPeriodMs int    `json:"heartbeat_period_ms"`
	LeaseMs           int    `json:"lease_ms"`
}

// HeartbeatParams is the params payload for MethodHeartbeat.
type HeartbeatParams struct {
	SessionID string `json:"session_id"`
	Seq       uint64 `json:"seq"`
}

// HeartbeatResult is the result payload for MethodHeartbeat.
type HeartbeatResult struct {
	AckSeq uint64 `json:"ack_seq"`
}

// TelemetryParams is the params payload for MethodTelemetry. It carries
// the session identifier plus a raw payload blob so the telemetry
// schema can evolve without changing this envelope.
type TelemetryParams struct {
	SessionID string          `json:"session_id"`
	Seq       uint64          `json:"seq,omitempty"`
	Data      json.RawMessage `json:"data,omitempty"`
}

// TelemetryResult is the (empty) result payload for MethodTelemetry.
type TelemetryResult struct{}

// RemoteCommand is the params payload for MethodRemoteCommand
// notifications sent from the backend to the agent. Args is left as raw
// JSON since its shape depends on Cmd.
type RemoteCommand struct {
	Cmd  string          `json:"cmd"`
	Args json.RawMessage `json:"args,omitempty"`
}

// CommandAckParams is the params payload for MethodCommandAck, sent by
// the agent to acknowledge a RemoteCommand it received.
type CommandAckParams struct {
	SessionID string `json:"session_id"`
	Cmd       string `json:"cmd"`
	Ok        bool   `json:"ok"`
	Message   string `json:"message,omitempty"`
}
