// Package transport is the thin, stdlib-only I/O layer that frames the
// JSON-RPC 2.0 envelope defined in internal/rpc as newline-delimited JSON
// over a net.Conn (one JSON object per line). It deliberately contains no
// session/state-machine decisions -- it only writes requests, correlates
// responses by id, and forwards backend->agent notifications (messages
// carrying a method but no matching pending call, e.g. remote.command) --
// so that internal/session stays the single place fail-safe connection
// logic lives.
package transport

import (
	"bufio"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net"
	"sync/atomic"
	"time"

	"github.com/minwoo1213/carla-mrm-lab/remote_ops/internal/rpc"
)

// Conn is a newline-delimited JSON-RPC 2.0 connection. It is built for the
// single-goroutine usage pattern used by cmd/agent's event loop: at most
// one Call in flight at a time on a given Conn. Concurrent Call invocations
// on the same Conn are not supported (no internal locking of the
// read/write path) -- callers needing concurrency should serialize calls
// themselves, exactly as the agent's single event-loop goroutine does.
type Conn struct {
	conn net.Conn
	r    *bufio.Reader

	nextID int64

	notifyCh chan rpc.Request
}

// notifyBuffer bounds how many backend->agent notifications Conn will hold
// before dropping the oldest-pending ones; a slow/absent consumer must
// never be able to block Call's read loop indefinitely.
const notifyBuffer = 16

// maxLineBytes bounds how large a single newline-delimited JSON-RPC line
// may grow before readLine gives up with an error. Without this, a
// misbehaving peer that never sends '\n' would make bufio.Reader.ReadString
// (or ReadSlice, chained across bufio.ErrBufferFull) accumulate an
// unbounded amount of memory. The check runs on each underlying buffer-full
// chunk (not just once at the end), so the accumulated buffer never grows
// far past this bound before the error fires.
const maxLineBytes = 1 << 20 // 1 MiB

// NewConn wraps an already-established net.Conn (e.g. from Dial or a
// listener's Accept) as a JSON-RPC newline-framed connection.
func NewConn(c net.Conn) *Conn {
	return &Conn{
		conn:     c,
		r:        bufio.NewReader(c),
		notifyCh: make(chan rpc.Request, notifyBuffer),
	}
}

// Dial opens a TCP connection to addr (host:port) with the given connect
// timeout and wraps it as a Conn.
func Dial(addr string, timeout time.Duration) (*Conn, error) {
	c, err := net.DialTimeout("tcp", addr, timeout)
	if err != nil {
		return nil, err
	}
	return NewConn(c), nil
}

// Close closes the underlying net.Conn.
func (c *Conn) Close() error {
	return c.conn.Close()
}

// Notifications returns the channel on which backend->agent notifications
// (JSON-RPC requests with a method but that never match a pending Call,
// e.g. remote.command) are delivered. It is buffered (notifyBuffer); if
// the caller does not keep up, the oldest undelivered notifications are
// silently dropped rather than risking a blocked read loop.
func (c *Conn) Notifications() <-chan rpc.Request {
	return c.notifyCh
}

// wireMessage is the superset decode target used to distinguish an
// incoming line's shape: a nonempty Method means it is a request/
// notification (e.g. remote.command); otherwise it is a response to a
// previous Call, correlated by ID.
type wireMessage struct {
	JSONRPC string          `json:"jsonrpc"`
	ID      int64           `json:"id,omitempty"`
	Method  string          `json:"method,omitempty"`
	Params  json.RawMessage `json:"params,omitempty"`
	Result  json.RawMessage `json:"result,omitempty"`
	Error   *rpc.Error      `json:"error,omitempty"`
}

// Call sends a JSON-RPC 2.0 request for method with params (nil for none),
// then blocks reading lines until it finds the Response whose id matches
// this call, deadline elapses, or an I/O/decode error occurs.
//
// deadline is applied to both the write and the subsequent read(s) via the
// underlying net.Conn's SetWriteDeadline/SetReadDeadline -- e.g. the
// agent's heartbeat lease -- so a backend that stops responding (without
// closing the socket) surfaces as a timeout error rather than a permanent
// hang. A zero deadline means no deadline (blocks indefinitely).
//
// Any well-formed line read while waiting that is a request/notification
// rather than our matching response (interleaved backend->agent traffic,
// e.g. remote.command) is forwarded to Notifications() and does not
// satisfy the wait; a response whose id does not match this call's id is
// ignored and the read loop continues (defensive against a misbehaving
// backend echoing a stale id).
func (c *Conn) Call(method string, params any, deadline time.Time) (json.RawMessage, error) {
	id := atomic.AddInt64(&c.nextID, 1)

	var rawParams json.RawMessage
	if params != nil {
		b, err := json.Marshal(params)
		if err != nil {
			return nil, fmt.Errorf("transport: marshal %s params: %w", method, err)
		}
		rawParams = b
	}

	req := rpc.Request{JSONRPC: "2.0", ID: id, Method: method, Params: rawParams}
	line, err := json.Marshal(req)
	if err != nil {
		return nil, fmt.Errorf("transport: marshal %s request: %w", method, err)
	}
	line = append(line, '\n')

	if !deadline.IsZero() {
		if err := c.conn.SetWriteDeadline(deadline); err != nil {
			return nil, fmt.Errorf("transport: set write deadline: %w", err)
		}
	}
	if _, err := c.conn.Write(line); err != nil {
		return nil, fmt.Errorf("transport: write %s request: %w", method, err)
	}

	if !deadline.IsZero() {
		if err := c.conn.SetReadDeadline(deadline); err != nil {
			return nil, fmt.Errorf("transport: set read deadline: %w", err)
		}
	}

	for {
		respLine, err := readLine(c.r)
		if err != nil {
			return nil, fmt.Errorf("transport: read %s response: %w", method, err)
		}

		var wire wireMessage
		if err := json.Unmarshal([]byte(respLine), &wire); err != nil {
			return nil, fmt.Errorf("transport: decode %s response: %w", method, err)
		}

		if wire.Method != "" {
			// Interleaved backend->agent notification; forward and keep
			// waiting for our response.
			notification := rpc.Request{JSONRPC: wire.JSONRPC, ID: wire.ID, Method: wire.Method, Params: wire.Params}
			select {
			case c.notifyCh <- notification:
			default:
				// Consumer isn't keeping up; drop rather than block.
			}
			continue
		}

		if wire.ID != id {
			// Stale/mismatched response id; keep waiting for ours.
			continue
		}

		if wire.Error != nil {
			return nil, wire.Error
		}
		return wire.Result, nil
	}
}

// readLine reads one newline-delimited line from r, chaining across
// bufio.ErrBufferFull so lines longer than the reader's internal buffer are
// still read correctly, while bailing out with an error once the
// accumulated line exceeds maxLineBytes (see its doc comment).
func readLine(r *bufio.Reader) (string, error) {
	var buf []byte
	for {
		chunk, err := r.ReadSlice('\n')
		buf = append(buf, chunk...)
		if err == nil {
			return string(buf), nil
		}
		if errors.Is(err, bufio.ErrBufferFull) {
			if len(buf) > maxLineBytes {
				return "", fmt.Errorf("transport: line exceeds %d bytes without newline", maxLineBytes)
			}
			continue
		}
		return "", err
	}
}

// ReadRequest reads one newline-delimited JSON-RPC request from r, blocking
// until a full line arrives, the peer closes the connection (io.EOF), or a
// decode error occurs. It is the server-side counterpart to Call: the mock
// backend (cmd/backend) uses it to read each incoming agent.register/
// agent.heartbeat/agent.telemetry request without re-implementing this
// package's newline/bufio line framing.
func ReadRequest(r *bufio.Reader) (rpc.Request, error) {
	line, err := readLine(r)
	if err != nil {
		return rpc.Request{}, err
	}
	var req rpc.Request
	if err := json.Unmarshal([]byte(line), &req); err != nil {
		return rpc.Request{}, fmt.Errorf("transport: decode request: %w", err)
	}
	return req, nil
}

// WriteResponse writes resp to w as a single newline-delimited JSON-RPC
// line. It is the server-side counterpart to Call's response handling; the
// mock backend uses it to reply to every request ReadRequest hands it.
func WriteResponse(w io.Writer, resp rpc.Response) error {
	data, err := json.Marshal(resp)
	if err != nil {
		return fmt.Errorf("transport: marshal response: %w", err)
	}
	data = append(data, '\n')
	_, err = w.Write(data)
	return err
}

// WriteNotification writes a JSON-RPC request with no id (a notification --
// no reply is expected, e.g. remote.command) to w as a single
// newline-delimited line. It is the backend-initiated counterpart to Call:
// unlike Call it does not wait for, or expect, a response.
func WriteNotification(w io.Writer, method string, params any) error {
	var rawParams json.RawMessage
	if params != nil {
		b, err := json.Marshal(params)
		if err != nil {
			return fmt.Errorf("transport: marshal %s notification params: %w", method, err)
		}
		rawParams = b
	}

	data, err := json.Marshal(rpc.Request{JSONRPC: "2.0", Method: method, Params: rawParams})
	if err != nil {
		return fmt.Errorf("transport: marshal %s notification: %w", method, err)
	}
	data = append(data, '\n')
	_, err = w.Write(data)
	return err
}

// IsTimeout reports whether err is (or wraps) a net.Error whose Timeout()
// is true -- i.e. a deadline set via Call's deadline parameter elapsed
// without a matching response, as opposed to a hard I/O error (closed
// connection, reset, EOF). Callers use this to distinguish
// session.HeartbeatTimeout from session.ConnLost.
func IsTimeout(err error) bool {
	var netErr net.Error
	return errors.As(err, &netErr) && netErr.Timeout()
}
