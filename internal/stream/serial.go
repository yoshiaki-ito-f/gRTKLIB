package stream

import (
	"context"
	"fmt"
	"strconv"
	"strings"
	"sync"
)

// serialPath は、port[:rate[:bits[:parity[:stop[:flow]]]]][#tcpport] を分けたもの。
type serialPath struct {
	device string
	rate   int
	bits   int
	parity byte // N、E、O
	stop   int
	rts    bool   // RTS/CTS の制御をする
	tcp    string // 受信したデータを配るポート。空なら配らない
}

func parseSerialPath(path string) (p serialPath, err error) {
	rest, tcp, _ := strings.Cut(path, "#")
	f := strings.Split(rest, ":")
	p = serialPath{device: f[0], rate: 9600, bits: 8, parity: 'N', stop: 1, tcp: tcp}
	bad := func(what string) (serialPath, error) {
		return p, fmt.Errorf("invalid serial %s: %q", what, path)
	}
	if p.device == "" {
		return bad("port name")
	}
	if !strings.HasPrefix(p.device, "/") {
		p.device = "/dev/" + p.device
	}
	at := func(i int) string {
		if i < len(f) {
			return f[i]
		}
		return ""
	}
	if s := at(1); s != "" {
		if p.rate, err = strconv.Atoi(s); err != nil || !validRate(p.rate) {
			return bad("bit rate")
		}
	}
	switch at(2) {
	case "", "8":
	case "7":
		p.bits = 7
	default:
		return bad("data bits")
	}
	switch s := strings.ToUpper(at(3)); s {
	case "":
	case "N", "E", "O":
		p.parity = s[0]
	default:
		return bad("parity")
	}
	switch at(4) {
	case "", "1":
	case "2":
		p.stop = 2
	default:
		return bad("stop bits")
	}
	switch at(5) {
	case "", "off":
	case "rts":
		p.rts = true
	default:
		return bad("flow control")
	}
	if tcp != "" {
		if err := checkPort(tcp, path); err != nil {
			return p, err
		}
	}
	return p, nil
}

// serial は、シリアルの機器。抜けたら、間を空けて開き直す。
type serial struct {
	*client
	mu    sync.Mutex
	path  serialPath
	relay *server // nil なら配らない
}

func openSerial(path string, mode Mode, o Options) (port, error) {
	p, err := parseSerialPath(path)
	if err != nil {
		return nil, err
	}
	first, err := openDevice(&p)
	if err != nil {
		return nil, err
	}
	s := &serial{path: p}
	s.client = &client{reconnect: o.Reconnect, name: p.device}
	if p.tcp != "" {
		if s.relay, err = openServer(":"+p.tcp, Write, nil); err != nil {
			first.Close()
			return nil, err
		}
		s.tap = func(b []byte) { _ = s.relay.write(b) }
	}
	s.connect = func(context.Context) (conn, []byte, error) {
		s.mu.Lock()
		p := s.path
		s.mu.Unlock()
		c, err := openDevice(&p)
		return c, nil, err
	}
	s.start(mode, first)
	return s, nil
}

// setRate は、通信の速さを変える。
func (s *serial) setRate(rate int) error {
	if !validRate(rate) {
		return fmt.Errorf("invalid serial bit rate: %d", rate)
	}
	s.mu.Lock()
	s.path.rate = rate
	p := s.path
	s.mu.Unlock()
	s.client.mu.Lock()
	l := s.client.link
	s.client.mu.Unlock()
	if l == nil {
		return errNotConnected
	}
	return configure(l.c, &p)
}

func (s *serial) Close() error {
	if s.relay != nil {
		s.relay.Close()
	}
	return s.client.Close()
}
