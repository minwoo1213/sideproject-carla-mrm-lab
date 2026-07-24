// Command mock-backend is a mock JSON-RPC 2.0/TCP backend for the Remote
// Ops Agent (M2, Task 4). It exists purely to exercise the agent (Task 3)
// and its fail-safe session state machine from the other side of the
// wire in this lab -- it is not, and does not attempt to be, the real
// Skylla backend.
//
// It accepts TCP connections (one goroutine per connection), and for each
// handles:
//
//   - agent.register: issues a fresh session_id and replies with the
//     heartbeat_period_ms/lease_ms the agent should use.
//   - agent.heartbeat: acks the given seq and refreshes the session's
//     last-seen time, provided the session is known and its lease has not
//     expired; otherwise replies with a JSON-RPC error.
//   - agent.telemetry: accepted unconditionally, empty result.
//
// The backend's own comms-loss story is intentionally simple: the primary
// way this lab simulates backend failure is SIGKILLing this process
// outright (the agent detects the dropped TCP connection directly). The
// per-session lease tracked here is a secondary correctness mechanism --
// for the case where the backend survives but one agent session goes
// stale -- so it stays a minimal, mutex-guarded map rather than a fuller
// eviction/sweep subsystem.
//
// Configuration is CLI flags only (stdlib flag package, no YAML parsing
// in Go), matching cmd/agent's convention.
package main

import (
	"bufio"
	"context"
	"crypto/rand"
	"encoding/hex"
	"encoding/json"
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

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/rpc"
	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/transport"
)

// JSON-RPC 2.0 error codes returned to agents. errCodeUnknownSession uses
// the -32000..-32099 "server error" reserved range since it is
// application-defined; the others are the standard reserved codes.
const (
	errCodeUnknownMethod  = -32601
	errCodeInvalidParams  = -32602
	errCodeInternal       = -32000
	errCodeUnknownSession = -32001
)

// sendCommandInterval is how often a connection's optional advisory
// remote.command notifier (--send-command) ticks. It is fixed rather than
// flag-configurable because the feature itself is advisory/optional --
// see the package doc and Config.SendCommand.
const sendCommandInterval = 500 * time.Millisecond

func main() {
	addr := flag.String("addr", "127.0.0.1:8787", "TCP address to listen on")
	heartbeatMs := flag.Int("heartbeat-ms", 100, "heartbeat_period_ms advertised to agents on agent.register")
	leaseMs := flag.Int("lease-ms", 300, "session lease (heartbeat timeout) in milliseconds")
	sendCommand := flag.Bool("send-command", false, "periodically send an advisory remote.command notification to connected agents")
	flag.Parse()

	cfg := Config{
		Addr:        *addr,
		HeartbeatMs: *heartbeatMs,
		LeaseMs:     *leaseMs,
		SendCommand: *sendCommand,
	}

	ln, err := net.Listen("tcp", cfg.Addr)
	if err != nil {
		log.Fatalf("mock-backend: listen %s: %v", cfg.Addr, err)
	}
	log.Printf("mock-backend: listening on %s", ln.Addr())

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	if err := run(ctx, ln, cfg, log.Printf); err != nil && !errors.Is(err, context.Canceled) {
		log.Fatalf("mock-backend: %v", err)
	}
}

// Config holds the backend's runtime parameters, populated from CLI flags
// in main.
type Config struct {
	Addr        string
	HeartbeatMs int
	LeaseMs     int
	SendCommand bool
}

// run serves connections on the already-listening ln until ctx is
// canceled, then closes ln and waits for every in-flight connection
// handler to return before returning ctx.Err(). It is the seam the test
// drives directly against an in-process listener bound to an ephemeral
// port, and the only thing main calls after resolving flags and creating
// the listener.
func run(ctx context.Context, ln net.Listener, cfg Config, logf func(format string, args ...any)) error {
	if logf == nil {
		logf = func(string, ...any) {}
	}

	s := newServer(cfg, logf)

	serveDone := make(chan struct{})
	go func() {
		defer close(serveDone)
		s.serve(ln)
	}()

	<-ctx.Done()
	_ = ln.Close()
	<-serveDone
	return ctx.Err()
}

// server is the mock backend's connection/session state. The session map
// is the only state shared across the per-connection goroutines serve
// spawns, so it alone is mutex-guarded (see touchSession/register); every
// other field is set once at construction and only read afterward.
type server struct {
	cfg   Config
	lease time.Duration
	logf  func(format string, args ...any)

	mu       sync.Mutex
	sessions map[string]time.Time // session_id -> last-seen time
}

func newServer(cfg Config, logf func(format string, args ...any)) *server {
	if logf == nil {
		logf = func(string, ...any) {}
	}
	return &server{
		cfg:      cfg,
		lease:    time.Duration(cfg.LeaseMs) * time.Millisecond,
		logf:     logf,
		sessions: make(map[string]time.Time),
	}
}

// serve accepts connections on ln, spawning one goroutine per connection,
// until ln.Accept() starts failing (the caller closed ln, e.g. because
// run's ctx was canceled), then waits for every in-flight connection
// goroutine to return before itself returning.
func (s *server) serve(ln net.Listener) {
	var wg sync.WaitGroup
	for {
		conn, err := ln.Accept()
		if err != nil {
			break
		}
		wg.Add(1)
		go func() {
			defer wg.Done()
			s.handleConn(conn)
		}()
	}
	wg.Wait()
}

// handleConn services one accepted connection until the peer closes it or
// a malformed frame is read, dispatching each request to the matching
// handler and writing back exactly one Response per Request.
//
// If cfg.SendCommand is set, a second goroutine (sendCommandLoop) also
// writes to conn on a timer; writeMu serializes every write to conn
// (responses and notifications alike) so the two goroutines can never
// interleave partial JSON lines on the wire. stop is closed on return so
// that goroutine is never left running past this connection's lifetime.
func (s *server) handleConn(conn net.Conn) {
	defer conn.Close()

	stop := make(chan struct{})
	defer close(stop)

	var writeMu sync.Mutex
	if s.cfg.SendCommand {
		go s.sendCommandLoop(conn, &writeMu, stop)
	}

	r := bufio.NewReader(conn)
	for {
		req, err := transport.ReadRequest(r)
		if err != nil {
			return
		}

		resp := s.dispatch(req)

		writeMu.Lock()
		err = transport.WriteResponse(conn, resp)
		writeMu.Unlock()
		if err != nil {
			return
		}
	}
}

// sendCommandLoop periodically writes an advisory remote.command
// notification to conn (serialized against handleConn's response writes
// via writeMu) until stop is closed. It is purely advisory -- nothing in
// the agent's fail-safe contract depends on receiving or acting on it --
// so a write error here just ends this loop rather than tearing down the
// connection; handleConn's read loop remains the sole source of truth for
// when the connection itself is dead.
func (s *server) sendCommandLoop(conn net.Conn, writeMu *sync.Mutex, stop <-chan struct{}) {
	ticker := time.NewTicker(sendCommandInterval)
	defer ticker.Stop()

	for {
		select {
		case <-stop:
			return
		case <-ticker.C:
			writeMu.Lock()
			err := transport.WriteNotification(conn, rpc.MethodRemoteCommand, rpc.RemoteCommand{Cmd: "noop"})
			writeMu.Unlock()
			if err != nil {
				return
			}
		}
	}
}

// dispatch routes req to its handler by method, returning the Response to
// write back. Every branch returns a Response with req.ID set (echoing the
// caller's id, per JSON-RPC 2.0), whether it carries a Result or an Error.
func (s *server) dispatch(req rpc.Request) rpc.Response {
	switch req.Method {
	case rpc.MethodRegister:
		return s.handleRegister(req.ID)
	case rpc.MethodHeartbeat:
		return s.handleHeartbeat(req.ID, req.Params)
	case rpc.MethodTelemetry:
		return s.handleTelemetry(req.ID)
	default:
		return errorResponse(req.ID, errCodeUnknownMethod, fmt.Sprintf("unknown method %q", req.Method))
	}
}

// handleRegister creates a new session (a fresh session_id first-seen
// now) and replies with the timing fields the agent should use for its
// own heartbeat cadence and lease.
func (s *server) handleRegister(id int64) rpc.Response {
	sessionID, err := newSessionID()
	if err != nil {
		return errorResponse(id, errCodeInternal, "failed to generate session id")
	}

	s.mu.Lock()
	s.sessions[sessionID] = time.Now()
	s.mu.Unlock()

	result, _ := json.Marshal(rpc.RegisterResult{
		SessionID:         sessionID,
		HeartbeatPeriodMs: s.cfg.HeartbeatMs,
		LeaseMs:           s.cfg.LeaseMs,
	})
	return rpc.Response{JSONRPC: "2.0", ID: id, Result: result}
}

// handleHeartbeat acks params.Seq if the session is known and its lease
// has not expired (refreshing its last-seen time as a side effect);
// otherwise it replies with errCodeUnknownSession.
func (s *server) handleHeartbeat(id int64, params json.RawMessage) rpc.Response {
	var hp rpc.HeartbeatParams
	if err := json.Unmarshal(params, &hp); err != nil {
		return errorResponse(id, errCodeInvalidParams, "malformed heartbeat params")
	}

	if !s.touchSession(hp.SessionID) {
		return errorResponse(id, errCodeUnknownSession, "unknown or expired session")
	}

	result, _ := json.Marshal(rpc.HeartbeatResult{AckSeq: hp.Seq})
	return rpc.Response{JSONRPC: "2.0", ID: id, Result: result}
}

// handleTelemetry accepts telemetry unconditionally and replies with the
// empty TelemetryResult; this mock backend does not store or forward
// telemetry data anywhere.
func (s *server) handleTelemetry(id int64) rpc.Response {
	result, _ := json.Marshal(rpc.TelemetryResult{})
	return rpc.Response{JSONRPC: "2.0", ID: id, Result: result}
}

// touchSession reports whether sessionID is known and not lease-expired,
// refreshing its last-seen time as a side effect if so. An
// expired-but-still-present session is evicted from the map right here
// (rather than left for some later sweep), so a subsequent heartbeat
// against the same stale id fails the "known" check outright. The lock is
// held only for this map lookup/update, never across I/O.
func (s *server) touchSession(sessionID string) bool {
	s.mu.Lock()
	defer s.mu.Unlock()

	lastSeen, ok := s.sessions[sessionID]
	if !ok {
		return false
	}
	if time.Since(lastSeen) > s.lease {
		delete(s.sessions, sessionID)
		return false
	}
	s.sessions[sessionID] = time.Now()
	return true
}

// errorResponse builds a JSON-RPC 2.0 Response carrying an Error rather
// than a Result, echoing id per the protocol.
func errorResponse(id int64, code int, message string) rpc.Response {
	return rpc.Response{JSONRPC: "2.0", ID: id, Error: &rpc.Error{Code: code, Message: message}}
}

// newSessionID generates an unpredictable session identifier via
// crypto/rand: session ids gate the heartbeat/lease check, so even in
// this mock backend they should not be easily guessable or collide.
func newSessionID() (string, error) {
	var b [8]byte
	if _, err := rand.Read(b[:]); err != nil {
		return "", fmt.Errorf("backend: generate session id: %w", err)
	}
	return hex.EncodeToString(b[:]), nil
}
