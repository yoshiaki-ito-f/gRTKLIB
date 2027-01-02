package stream

import (
	"errors"
	"fmt"
	"io"
	"net"
	"sync"
)

// maxDatagram は、1回に送る長さの上限(バイト)。途中の経路で分割されない長さにする。
const maxDatagram = 1400

// udp は、UDP の受信か送信。届いたかどうかは分からない。
type udp struct {
	c    net.PacketConn
	to   net.Addr // 送信先。受信なら nil
	name string
	in   chan []byte
	done chan struct{}
	once sync.Once

	mu  sync.Mutex
	err error // 最後の送信の誤り
}

func openUDPServer(path string, mode Mode) (port, error) {
	if mode != Read {
		return nil, errors.New("udpsvr is only for input")
	}
	a := parseAddress(path)
	if a.port == "" {
		return nil, fmt.Errorf("listening port must be :port: %q", path)
	}
	if err := checkPort(a.port, path); err != nil {
		return nil, err
	}
	c, err := net.ListenPacket("udp", ":"+a.port)
	if err != nil {
		return nil, fmt.Errorf("cannot listen on port %s: %w", a.port, err)
	}
	u := &udp{c: c, name: ":" + a.port, in: make(chan []byte, queueSize), done: make(chan struct{})}
	go u.receive()
	return u, nil
}

func openUDPClient(path string, mode Mode) (port, error) {
	if mode == Read {
		return nil, errors.New("udpcli is only for output")
	}
	a := parseAddress(path)
	if a.host == "" || a.port == "" {
		return nil, fmt.Errorf("address must be host:port: %q", path)
	}
	if err := checkPort(a.port, path); err != nil {
		return nil, err
	}
	to, err := net.ResolveUDPAddr("udp", net.JoinHostPort(a.host, a.port))
	if err != nil {
		return nil, err
	}
	c, err := net.ListenPacket("udp", ":0")
	if err != nil {
		return nil, err
	}
	return &udp{c: c, to: to, name: a.host, done: make(chan struct{})}, nil
}

func (u *udp) receive() {
	buf := make([]byte, 65536)
	for {
		n, _, err := u.c.ReadFrom(buf)
		if n > 0 {
			select {
			case u.in <- append([]byte(nil), buf[:n]...):
			case <-u.done:
			}
		}
		if err != nil {
			u.Close()
			return
		}
	}
}

func (u *udp) read() (Chunk, error) { // 送信では in が nil なので、閉じるまで待つ
	select {
	case b := <-u.in:
		return Chunk{Data: b}, nil
	case <-u.done:
		return Chunk{}, io.EOF
	}
}

func (u *udp) write(b []byte) error {
	if u.to == nil {
		return errors.New("cannot write to udpsvr")
	}
	var err error
	for len(b) > 0 && err == nil {
		n := min(len(b), maxDatagram)
		_, err = u.c.WriteTo(b[:n], u.to)
		b = b[n:]
	}
	u.mu.Lock()
	u.err = err
	u.mu.Unlock()
	return err
}

func (u *udp) status() (State, string) {
	select {
	case <-u.done:
		return Closed, ""
	default:
	}
	u.mu.Lock()
	defer u.mu.Unlock()
	if u.err != nil {
		return Failed, u.err.Error()
	}
	return Connected, u.name
}

func (u *udp) Close() error {
	u.once.Do(func() {
		close(u.done)
		u.c.Close()
	})
	return nil
}
