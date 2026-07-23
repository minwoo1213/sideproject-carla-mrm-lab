package session

import (
	"reflect"
	"testing"
	"time"
)

// allStates and allEvents enumerate every value of State and Event so the
// invariant test below can exhaustively cross-check every (state, event)
// pair, not just the ones named in the transition table.
var allStates = []State{Disconnected, Connecting, Connected, Degraded}
var allEvents = []Event{DialStarted, Registered, HeartbeatAcked, HeartbeatTimeout, ConnLost, BackoffElapsed}

func testConfig() Config {
	return Config{BaseBackoff: 100 * time.Millisecond, MaxBackoff: 5 * time.Second}
}

// TestHandle_TransitionTable is the exhaustive (state, event) -> (state,
// actions) conformance table for the connection state machine. It covers
// all 4 states x 6 events = 24 pairs so every documented transition, and
// every explicit "stay put, no action" default, is pinned down.
func TestHandle_TransitionTable(t *testing.T) {
	cases := []struct {
		name        string
		start       State
		event       Event
		wantState   State
		wantActions []Action
	}{
		// Disconnected
		{"disconnected/dialStarted->connecting+dial", Disconnected, DialStarted, Connecting, []Action{Dial}},
		{"disconnected/backoffElapsed->connecting+dial", Disconnected, BackoffElapsed, Connecting, []Action{Dial}},
		{"disconnected/registered->stay,noop", Disconnected, Registered, Disconnected, nil},
		{"disconnected/heartbeatAcked->stay,noop", Disconnected, HeartbeatAcked, Disconnected, nil},
		{"disconnected/heartbeatTimeout->stay,noop", Disconnected, HeartbeatTimeout, Disconnected, nil},
		{"disconnected/connLost->stay,noop", Disconnected, ConnLost, Disconnected, nil},

		// Connecting
		{"connecting/registered->connected+emitAlive", Connecting, Registered, Connected, []Action{EmitAlive}},
		{"connecting/connLost->disconnected+scheduleBackoff", Connecting, ConnLost, Disconnected, []Action{ScheduleBackoff}},
		{"connecting/heartbeatTimeout->disconnected+scheduleBackoff", Connecting, HeartbeatTimeout, Disconnected, []Action{ScheduleBackoff}},
		{"connecting/dialStarted->stay,noop", Connecting, DialStarted, Connecting, nil},
		{"connecting/heartbeatAcked->stay,noop", Connecting, HeartbeatAcked, Connecting, nil},
		{"connecting/backoffElapsed->stay,noop", Connecting, BackoffElapsed, Connecting, nil},

		// Connected
		{"connected/heartbeatAcked->connected,noop", Connected, HeartbeatAcked, Connected, nil},
		{"connected/heartbeatTimeout->degraded+suppressAlive", Connected, HeartbeatTimeout, Degraded, []Action{SuppressAlive}},
		{"connected/connLost->disconnected+suppressAlive+scheduleBackoff", Connected, ConnLost, Disconnected, []Action{SuppressAlive, ScheduleBackoff}},
		{"connected/dialStarted->stay,noop", Connected, DialStarted, Connected, nil},
		{"connected/registered->stay,noop", Connected, Registered, Connected, nil},
		{"connected/backoffElapsed->stay,noop", Connected, BackoffElapsed, Connected, nil},

		// Degraded
		{"degraded/heartbeatAcked->connected+emitAlive", Degraded, HeartbeatAcked, Connected, []Action{EmitAlive}},
		{"degraded/heartbeatTimeout->disconnected+scheduleBackoff", Degraded, HeartbeatTimeout, Disconnected, []Action{ScheduleBackoff}},
		{"degraded/connLost->disconnected+scheduleBackoff", Degraded, ConnLost, Disconnected, []Action{ScheduleBackoff}},
		{"degraded/dialStarted->stay,noop", Degraded, DialStarted, Degraded, nil},
		{"degraded/registered->stay,noop", Degraded, Registered, Degraded, nil},
		{"degraded/backoffElapsed->stay,noop", Degraded, BackoffElapsed, Degraded, nil},
	}

	if len(cases) != len(allStates)*len(allEvents) {
		t.Fatalf("transition table has %d cases; want exhaustive %d (states x events)", len(cases), len(allStates)*len(allEvents))
	}

	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			sm := &SM{cfg: testConfig(), state: tc.start}

			gotActions := sm.Handle(tc.event)

			if sm.State() != tc.wantState {
				t.Errorf("State() = %v; want %v", sm.State(), tc.wantState)
			}
			if !reflect.DeepEqual(gotActions, tc.wantActions) {
				t.Errorf("Handle(%v) actions = %v; want %v", tc.event, gotActions, tc.wantActions)
			}
		})
	}
}

// TestInvariant_EmitAliveOnlyIntoConnected is the fail-safe invariant test:
// it iterates every (state, event) pair -- not just the ones named in the
// transition table -- and asserts that EmitAlive is never returned unless
// the resulting state is Connected. This guarantees the agent can never be
// told to signal "link alive" except when it has genuinely just reached
// (or re-reached) Connected.
func TestInvariant_EmitAliveOnlyIntoConnected(t *testing.T) {
	for _, start := range allStates {
		for _, event := range allEvents {
			sm := &SM{cfg: testConfig(), state: start}

			actions := sm.Handle(event)

			emits := false
			for _, a := range actions {
				if a == EmitAlive {
					emits = true
				}
			}
			if emits && sm.State() != Connected {
				t.Errorf("Handle(start=%v, event=%v) returned EmitAlive but landed in %v, not Connected", start, event, sm.State())
			}
		}
	}
}

// TestInvariant_SuppressAliveOnlyOutOfConnected mirrors the EmitAlive
// invariant from the other direction: SuppressAlive must only ever be
// returned on a transition whose *source* state was Connected.
func TestInvariant_SuppressAliveOnlyOutOfConnected(t *testing.T) {
	for _, start := range allStates {
		for _, event := range allEvents {
			sm := &SM{cfg: testConfig(), state: start}

			actions := sm.Handle(event)

			suppresses := false
			for _, a := range actions {
				if a == SuppressAlive {
					suppresses = true
				}
			}
			if suppresses && start != Connected {
				t.Errorf("Handle(start=%v, event=%v) returned SuppressAlive but start state was not Connected", start, event)
			}
		}
	}
}

// TestNew_InitialStateIsDisconnected asserts a fresh SM starts Disconnected,
// which is the only fail-safe initial state (never able to emit alive).
func TestNew_InitialStateIsDisconnected(t *testing.T) {
	sm := New(testConfig())
	if sm.State() != Disconnected {
		t.Errorf("New(...).State() = %v; want Disconnected", sm.State())
	}
}

// TestBackoff_MonotonicAndCapped asserts Backoff grows strictly with the
// attempt count and saturates at MaxBackoff instead of overflowing/wrapping,
// including for pathologically large attempt counts (a long-disconnected
// agent must never compute a negative or nonsensical backoff).
func TestBackoff_MonotonicAndCapped(t *testing.T) {
	cfg := testConfig()
	sm := New(cfg)

	b0 := sm.Backoff(0)
	b1 := sm.Backoff(1)
	b2 := sm.Backoff(2)

	if b0 != cfg.BaseBackoff {
		t.Errorf("Backoff(0) = %v; want BaseBackoff %v", b0, cfg.BaseBackoff)
	}
	if !(b0 < b1 && b1 < b2) {
		t.Errorf("Backoff not strictly monotonic: Backoff(0)=%v, Backoff(1)=%v, Backoff(2)=%v", b0, b1, b2)
	}

	// 100ms << 10 = 102.4s, well past the 5s cap.
	if got := sm.Backoff(10); got != cfg.MaxBackoff {
		t.Errorf("Backoff(10) = %v; want capped at MaxBackoff %v", got, cfg.MaxBackoff)
	}

	// Pathologically large attempt must still saturate at MaxBackoff, and
	// must never go negative (which a naive `BaseBackoff << attempt` would
	// risk once the shift overflows int64).
	extreme := sm.Backoff(1_000_000)
	if extreme != cfg.MaxBackoff {
		t.Errorf("Backoff(1_000_000) = %v; want MaxBackoff %v", extreme, cfg.MaxBackoff)
	}
	if extreme < 0 {
		t.Errorf("Backoff(1_000_000) = %v; must never be negative", extreme)
	}

	// A negative attempt is clamped to attempt 0, not treated as "more
	// backed off than attempt 0".
	if got := sm.Backoff(-5); got != cfg.BaseBackoff {
		t.Errorf("Backoff(-5) = %v; want clamped to BaseBackoff %v", got, cfg.BaseBackoff)
	}
}
