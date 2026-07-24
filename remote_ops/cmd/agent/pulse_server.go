package main

import (
	"encoding/json"
	"net"
	"sync"
	"time"
)

// pulseServer owns the UDS listener the agent's bridge client(s) connect
// to, and broadcasts alive pulses to every currently connected client. It
// holds no session-state-machine logic: the caller (orchestrator) decides
// *whether* to call send at all; pulseServer only decides *how* to fan a
// pulse out to however many clients happen to be connected right now.
type pulseServer struct {
	ln net.Listener

	mu      sync.Mutex
	clients []net.Conn
}

func newPulseServer(ln net.Listener) *pulseServer {
	return &pulseServer{ln: ln}
}

// acceptLoop accepts bridge client connections until the listener is
// closed (by Close), at which point Accept returns an error and this
// returns. Run it in its own goroutine; it is the only goroutine that
// calls Accept on ln.
func (p *pulseServer) acceptLoop(logf func(format string, args ...any)) {
	for {
		c, err := p.ln.Accept()
		if err != nil {
			return
		}
		logf("pulse server: bridge client connected from %s", c.RemoteAddr())
		p.mu.Lock()
		p.clients = append(p.clients, c)
		p.mu.Unlock()
	}
}

// send writes a single alive pulse line to every currently connected
// client. Each write is bounded by pulseWriteTimeout; any client whose
// write fails or times out is closed and dropped from the client list, so
// a stalled or dead bridge client can never block or crash the agent's
// heartbeat loop. Safe to call even with zero connected clients (no-op).
func (p *pulseServer) send(seq uint64, tsNs int64) {
	line, err := json.Marshal(alivePulse{Type: "alive", Seq: seq, TsNs: tsNs})
	if err != nil {
		return
	}
	line = append(line, '\n')

	p.mu.Lock()
	defer p.mu.Unlock()

	kept := p.clients[:0]
	for _, c := range p.clients {
		_ = c.SetWriteDeadline(time.Now().Add(pulseWriteTimeout))
		if _, err := c.Write(line); err != nil {
			c.Close()
			continue
		}
		kept = append(kept, c)
	}
	p.clients = kept
}

// Close closes every connected client and the listener itself, causing
// acceptLoop's blocked Accept to return and that goroutine to exit. Safe
// to call more than once.
func (p *pulseServer) Close() error {
	p.mu.Lock()
	clients := p.clients
	p.clients = nil
	p.mu.Unlock()

	for _, c := range clients {
		c.Close()
	}
	return p.ln.Close()
}
