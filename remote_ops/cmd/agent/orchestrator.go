package main

import (
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"time"

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/rpc"
	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/session"
	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/transport"
)

// orchestrator is the single event-loop goroutine that drives
// internal/session.SM: dial -> agent.register -> heartbeat on cadence,
// translating transport results into session.Events, and gating the UDS
// alive pulse strictly on the SM's current state. All of its methods are
// intended to run on one goroutine (per session.SM's own concurrency
// contract); it holds no locks because there is no concurrent access.
type orchestrator struct {
	cfg    Config
	sm     *session.SM
	pulses *pulseServer
	logf   func(format string, args ...any)

	// pulseEnabled mirrors the SM's EmitAlive/SuppressAlive edges. It is
	// intentionally redundant with checking sm.State() == Connected
	// directly (see heartbeatLoop): both must agree before a pulse is
	// ever sent, as defense-in-depth for the fail-safe invariant.
	pulseEnabled bool

	// attempt is the reconnect attempt counter: the number of consecutive
	// connection failures since the last successful Registered event.
	// nextBackoff is computed from its value *before* incrementing (see
	// handle), so the first retry after a single failure sleeps
	// sm.Backoff(0) == BaseBackoff, matching session.SM's own contract
	// that Backoff(0) is the base case, not sm.Backoff(1).
	attempt     int
	nextBackoff time.Duration
}

// handle feeds ev into the state machine, applies every returned Action to
// this orchestrator's local bookkeeping (pulse gate, backoff counter), and
// returns the actions for logging. Per session.SM's documented contract,
// Handle must only ever be called from this single goroutine.
func (o *orchestrator) handle(ev session.Event) []session.Action {
	actions := o.sm.Handle(ev)
	for _, a := range actions {
		switch a {
		case session.EmitAlive:
			o.pulseEnabled = true
		case session.SuppressAlive:
			o.pulseEnabled = false
		case session.ScheduleBackoff:
			o.nextBackoff = o.sm.Backoff(o.attempt)
			o.attempt++
		case session.Dial:
			// No I/O side effect here: the caller always dials
			// immediately after feeding DialStarted/BackoffElapsed
			// regardless of this action; it exists so this switch stays
			// exhaustive and self-documenting.
		}
	}
	if ev == session.Registered {
		o.attempt = 0
	}
	o.logf("session: %s -> %v (state=%s)", ev, actions, o.sm.State())
	return actions
}

// classifyErr maps a transport error to the session.Event it represents: a
// deadline elapsing (session.HeartbeatTimeout, e.g. from IsTimeout) versus
// any other I/O or decode failure (session.ConnLost). Both a hard I/O
// error and a JSON-decode failure map to ConnLost -- a corrupted or
// partial frame means the byte stream itself is no longer trustworthy, so
// the fail-safe choice is to give up on this connection entirely rather
// than guess at recovery.
func classifyErr(err error) session.Event {
	if transport.IsTimeout(err) {
		return session.HeartbeatTimeout
	}
	return session.ConnLost
}

// runLoop is the top-level reconnect loop: dial, register, heartbeat until
// the connection is lost, sleep off the reconnect backoff, repeat. It
// returns when ctx is canceled (returning ctx.Err()); on any connection
// failure it loops back around rather than returning, since a fully
// self-healing reconnect loop is exactly the agent's fail-safe contract.
func (o *orchestrator) runLoop(ctx context.Context) error {
	first := true
	for {
		select {
		case <-ctx.Done():
			return ctx.Err()
		default:
		}

		if first {
			o.handle(session.DialStarted)
			first = false
		} else {
			if !o.sleepBackoff(ctx) {
				return ctx.Err()
			}
			o.handle(session.BackoffElapsed)
		}

		conn, err := transport.Dial(o.cfg.BackendAddr, dialTimeout)
		if err != nil {
			o.logf("dial %s failed: %v", o.cfg.BackendAddr, err)
			o.handle(classifyErr(err))
			continue
		}

		sessionID, err := o.register(conn)
		if err != nil {
			o.logf("register failed: %v", err)
			conn.Close()
			o.handle(classifyErr(err))
			continue
		}

		o.handle(session.Registered)
		o.logf("registered: session_id=%s", sessionID)

		o.heartbeatLoop(ctx, conn, sessionID)
		conn.Close()
	}
}

// sleepBackoff blocks for the reconnect backoff computed the last time
// handle observed a ScheduleBackoff action (o.nextBackoff), returning
// false without blocking further if ctx is canceled first.
func (o *orchestrator) sleepBackoff(ctx context.Context) bool {
	d := o.nextBackoff
	if d <= 0 {
		return true
	}
	select {
	case <-ctx.Done():
		return false
	case <-time.After(d):
		return true
	}
}

// register performs the agent.register call (bounded by the configured
// lease) and returns the backend-assigned session id.
func (o *orchestrator) register(conn *transport.Conn) (string, error) {
	result, err := conn.Call(rpc.MethodRegister, nil, time.Now().Add(o.cfg.Lease))
	if err != nil {
		return "", err
	}

	var rr rpc.RegisterResult
	if err := json.Unmarshal(result, &rr); err != nil {
		return "", fmt.Errorf("agent: decode register result: %w", err)
	}
	if rr.SessionID == "" {
		return "", errors.New("agent: register: backend returned empty session_id")
	}
	return rr.SessionID, nil
}

// heartbeatLoop calls agent.heartbeat on cfg.HeartbeatPeriod cadence over
// conn until ctx is canceled or the state machine reaches Disconnected
// (the connection is presumed dead and the caller must redial). At each
// tick, once the resulting event has been fed to the state machine, it
// emits exactly one alive pulse if -- and only if -- both pulseEnabled
// (the SM's own EmitAlive/SuppressAlive edge) and a direct sm.State()
// check agree the session is Connected right now.
func (o *orchestrator) heartbeatLoop(ctx context.Context, conn *transport.Conn, sessionID string) {
	var seq uint64
	for {
		select {
		case <-ctx.Done():
			return
		default:
		}

		start := time.Now()
		seq++

		params := rpc.HeartbeatParams{SessionID: sessionID, Seq: seq}
		result, err := conn.Call(rpc.MethodHeartbeat, params, start.Add(o.cfg.Lease))

		var ev session.Event
		switch {
		case err != nil:
			ev = classifyErr(err)
			o.logf("heartbeat seq=%d failed: %v (event=%s)", seq, err, ev)
		default:
			var hr rpc.HeartbeatResult
			if decodeErr := json.Unmarshal(result, &hr); decodeErr != nil {
				o.logf("heartbeat seq=%d: malformed ack: %v", seq, decodeErr)
				ev = session.ConnLost
			} else {
				ev = session.HeartbeatAcked
			}
		}

		o.handle(ev)

		if o.pulseEnabled && o.sm.State() == session.Connected {
			o.pulses.send(seq, time.Now().UnixNano())
		}

		if o.sm.State() == session.Disconnected {
			return
		}

		if wait := o.cfg.HeartbeatPeriod - time.Since(start); wait > 0 {
			select {
			case <-ctx.Done():
				return
			case <-time.After(wait):
			}
		}
	}
}
