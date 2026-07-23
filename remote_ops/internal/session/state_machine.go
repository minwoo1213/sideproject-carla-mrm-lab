// Package session implements the pure connection state machine for the
// Remote Ops Agent's JSON-RPC session with the backend. It is the "pure
// decision class" half of the pure-decision / thin-I/O-wrapper split used
// throughout this project (mirroring the C++ Layer 1 pattern): given the
// current state and an incoming event, it deterministically decides the
// next state and which side-effecting Actions the (later, I/O-owning)
// caller should perform.
//
// This package is intentionally stdlib-only and MUST NEVER import "net",
// call time.Now, or call time.Sleep. It only uses time.Duration as a
// value type for configuring and computing backoff durations; it never
// reads or blocks on the wall clock itself. All actual dialing, timers,
// and socket I/O live in later tasks that wrap this state machine.
//
// The single most important property this package provides is the
// fail-safe invariant: EmitAlive -- the action that tells the I/O layer
// it is safe to emit the agent's "alive" pulse -- is returned by Handle
// if and only if the transition lands in Connected. No other transition,
// under any state or event, may return EmitAlive. This is enforced by
// the exhaustive transition table below and is explicitly tested in
// state_machine_test.go.
package session

import (
	"fmt"
	"time"
)

// State is the connection state of the agent's session with the backend.
type State int

const (
	// Disconnected is the initial state and the state reached whenever
	// the connection is lost or a (re)connection attempt fails. No
	// alive pulse may ever be emitted while Disconnected.
	Disconnected State = iota
	// Connecting is entered after a dial attempt starts; the agent is
	// waiting for the backend to acknowledge registration.
	Connecting
	// Connected is the only state in which the agent is allowed to
	// emit its alive pulse.
	Connected
	// Degraded is entered when a heartbeat is missed while Connected;
	// the session is not yet declared lost, but the alive pulse is
	// suppressed until a heartbeat is acknowledged again.
	Degraded
)

// String implements fmt.Stringer for readable test failures and logs.
func (s State) String() string {
	switch s {
	case Disconnected:
		return "Disconnected"
	case Connecting:
		return "Connecting"
	case Connected:
		return "Connected"
	case Degraded:
		return "Degraded"
	default:
		return fmt.Sprintf("State(%d)", int(s))
	}
}

// Event is an input to the state machine, produced by the (later) thin
// I/O layer -- e.g. a socket connecting, an RPC reply arriving, or a
// timer firing -- and fed into Handle.
type Event int

const (
	// DialStarted signals a new TCP dial attempt has begun.
	DialStarted Event = iota
	// Registered signals the backend acknowledged agent.register.
	Registered
	// HeartbeatAcked signals the backend acknowledged a heartbeat.
	HeartbeatAcked
	// HeartbeatTimeout signals a heartbeat (or registration) reply did
	// not arrive in time.
	HeartbeatTimeout
	// ConnLost signals the underlying connection was lost (e.g. socket
	// closed or read/write error).
	ConnLost
	// BackoffElapsed signals the scheduled reconnect backoff timer has
	// fired and a new dial attempt should begin.
	BackoffElapsed
)

// String implements fmt.Stringer for readable test failures and logs.
func (e Event) String() string {
	switch e {
	case DialStarted:
		return "DialStarted"
	case Registered:
		return "Registered"
	case HeartbeatAcked:
		return "HeartbeatAcked"
	case HeartbeatTimeout:
		return "HeartbeatTimeout"
	case ConnLost:
		return "ConnLost"
	case BackoffElapsed:
		return "BackoffElapsed"
	default:
		return fmt.Sprintf("Event(%d)", int(e))
	}
}

// Action is a side effect the (later) thin I/O layer must perform in
// response to a Handle call. The state machine itself never performs
// these effects -- it only decides which ones are required.
type Action int

const (
	// EmitAlive tells the I/O layer it is now safe to emit the agent's
	// alive pulse. Returned only on transitions landing in Connected.
	EmitAlive Action = iota
	// SuppressAlive tells the I/O layer to stop emitting the alive
	// pulse. Returned only on transitions leaving Connected.
	SuppressAlive
	// ScheduleBackoff tells the I/O layer to start the reconnect
	// backoff timer (duration computed via SM.Backoff).
	ScheduleBackoff
	// Dial tells the I/O layer to begin a new connection attempt.
	Dial
)

// String implements fmt.Stringer for readable test failures and logs.
func (a Action) String() string {
	switch a {
	case EmitAlive:
		return "EmitAlive"
	case SuppressAlive:
		return "SuppressAlive"
	case ScheduleBackoff:
		return "ScheduleBackoff"
	case Dial:
		return "Dial"
	default:
		return fmt.Sprintf("Action(%d)", int(a))
	}
}

// Config holds the pure parameters for backoff computation. BaseBackoff
// and MaxBackoff are plain time.Duration values (typed int64 durations),
// not wall-clock reads: SM never calls time.Now or time.Sleep.
type Config struct {
	BaseBackoff time.Duration
	MaxBackoff  time.Duration
}

// SM is the pure connection state machine. It holds no I/O handles, no
// timers, and no wall-clock references -- only the current State and the
// Config needed to compute backoff durations.
type SM struct {
	cfg   Config
	state State
}

// New returns an SM starting in Disconnected, the only fail-safe initial
// state (it can never emit the alive pulse until a real transition into
// Connected occurs).
func New(cfg Config) *SM {
	return &SM{cfg: cfg, state: Disconnected}
}

// State returns the current state.
func (s *SM) State() State {
	return s.state
}

// Handle applies event e to the state machine's current state, updates
// the state, and returns the Actions the caller must now perform. It is
// pure aside from mutating s.state: given the same starting state and
// event it always returns the same next state and actions.
//
// Handle is NOT concurrency-safe: it reads and mutates s.state with no
// locking. Callers (the agent's event loop, in a later task) must invoke
// Handle from a single goroutine only; if multiple goroutines need to feed
// it events, they must serialize those calls themselves (e.g. by funneling
// events through a channel that a single goroutine drains and calls Handle
// with).
func (s *SM) Handle(e Event) []Action {
	next, actions := transition(s.state, e)
	s.state = next
	return actions
}

// transition is the exhaustive, side-effect-free transition table:
// (current state, event) -> (next state, actions). Any (state, event)
// pair not explicitly listed leaves the state unchanged and returns no
// actions ("stay put, no-op"), per the task's transition table.
//
// The fail-safe invariant enforced here by construction: the only lines
// that return EmitAlive are the two that transition *into* Connected
// (Connecting+Registered and Degraded+HeartbeatAcked). No other line, in
// any state, returns EmitAlive.
func transition(cur State, e Event) (State, []Action) {
	switch cur {
	case Disconnected:
		switch e {
		case DialStarted:
			return Connecting, []Action{Dial}
		case BackoffElapsed:
			return Connecting, []Action{Dial}
		default:
			return Disconnected, nil
		}

	case Connecting:
		switch e {
		case Registered:
			return Connected, []Action{EmitAlive}
		case ConnLost:
			return Disconnected, []Action{ScheduleBackoff}
		case HeartbeatTimeout:
			// A registration attempt that never got acknowledged in
			// time is treated as a failed connection attempt.
			return Disconnected, []Action{ScheduleBackoff}
		default:
			return Connecting, nil
		}

	case Connected:
		switch e {
		case HeartbeatAcked:
			// Already pulsing; no new edge action.
			return Connected, nil
		case HeartbeatTimeout:
			return Degraded, []Action{SuppressAlive}
		case ConnLost:
			return Disconnected, []Action{SuppressAlive, ScheduleBackoff}
		default:
			return Connected, nil
		}

	case Degraded:
		switch e {
		case HeartbeatAcked:
			// Recovered.
			return Connected, []Action{EmitAlive}
		case HeartbeatTimeout:
			return Disconnected, []Action{ScheduleBackoff}
		case ConnLost:
			return Disconnected, []Action{ScheduleBackoff}
		default:
			return Degraded, nil
		}

	default:
		// Unreachable for the four defined states, but keeps
		// transition total (no panic) if State is ever misused.
		return cur, nil
	}
}

// Backoff computes the deterministic exponential reconnect backoff for
// the given attempt count: min(BaseBackoff * 2^attempt, MaxBackoff), with
// no random jitter (kept deterministic for reproducible e2e tests).
//
// It is computed by iterative doubling rather than a literal
// `BaseBackoff << attempt` bit shift: attempt is caller-controlled and
// can in principle be arbitrarily large (e.g. an agent stuck retrying for
// a long time), and shifting a 64-bit time.Duration by a large count can
// overflow and wrap -- including going negative -- before a naive min()
// would ever see the cap. Checking the cap before each doubling step
// guarantees the result is always in [BaseBackoff, MaxBackoff] and the
// loop terminates in O(log2(MaxBackoff/BaseBackoff)) steps regardless of
// how large attempt is.
func (s *SM) Backoff(attempt int) time.Duration {
	if attempt < 0 {
		attempt = 0
	}
	backoff := s.cfg.BaseBackoff
	if backoff <= 0 {
		return 0
	}
	for i := 0; i < attempt; i++ {
		if backoff >= s.cfg.MaxBackoff {
			return s.cfg.MaxBackoff
		}
		backoff *= 2
	}
	if backoff > s.cfg.MaxBackoff {
		return s.cfg.MaxBackoff
	}
	return backoff
}
