package stream

import (
	"context"
	"errors"
	"fmt"
	"io"
	"maps"
	"net"
	"os"
	"slices"
	"sync"
	"sync/atomic"
	"time"
)

const (
	maxClients = 32 // サーバーにつなげる相手の数
	queueSize  = 256
	sendTime   = 10 * time.Second // 1回の送信を待つ時間の上限
	dialTime   = 10 * time.Second
)

// conn は、切れることのある接続。net.Conn とシリアルの機器が当てはまる。
type conn interface {
	io.ReadWriteCloser
	SetReadDeadline(time.Time) error
	SetWriteDeadline(time.Time) error
}

// link は、つながっている1つの相手。書き込みは専用の goroutine が行う。
type link struct {
	c    conn
	out  chan []byte
	done chan struct{}
	once sync.Once
	err  error // 切れた理由。done が閉じた後に読む

	pending atomic.Int64 // 書き終わっていないバイト数
}

func newLink(c conn) *link {
	l := &link{c: c, out: make(chan []byte, queueSize), done: make(chan struct{})}
	go func() {
		for {
			select {
			case b := <-l.out:
				_ = c.SetWriteDeadline(time.Now().Add(sendTime))
				if _, err := c.Write(b); err != nil {
					l.close(err)
					return
				}
				l.pending.Add(-int64(len(b)))
			case <-l.done:
				return
			}
		}
	}()
	return l
}

func (l *link) close(err error) {
	l.once.Do(func() {
		l.err = err
		close(l.done)
		l.c.Close()
	})
}

func (l *link) write(b []byte) error {
	l.pending.Add(int64(len(b)))
	select {
	case l.out <- append([]byte(nil), b...):
		return nil
	case <-l.done:
		return errNotConnected
	default:
		l.pending.Add(-int64(len(b)))
		return errDropped
	}
}

func (l *link) writeWait(ctx context.Context, b []byte) error {
	l.pending.Add(int64(len(b)))
	select {
	case l.out <- append([]byte(nil), b...):
		return nil
	case <-l.done:
		return errNotConnected
	case <-ctx.Done():
		l.pending.Add(-int64(len(b)))
		return ctx.Err()
	}
}

// receive は、切れるまで読んで in に渡す。in が nil なら捨てる。timeout は、受信が途絶えたとみなす
// までの時間で、0 なら待ち続ける。
func (l *link) receive(in chan<- []byte, timeout time.Duration) {
	buf := make([]byte, blockSize)
	for {
		var limit time.Time
		if timeout > 0 {
			limit = time.Now().Add(timeout)
		}
		_ = l.c.SetReadDeadline(limit)
		n, err := l.c.Read(buf)
		if n > 0 && in != nil {
			select {
			case in <- append([]byte(nil), buf[:n]...):
			case <-l.done:
				return
			}
		}
		if err != nil {
			if errors.Is(err, os.ErrDeadlineExceeded) {
				err = errors.New("timeout")
			} else {
				err = errors.New("disconnected")
			}
			l.close(err)
			return
		}
	}
}

// client は、相手につなぎ、切れたら間を空けてつなぎ直す。
type client struct {
	connect   func(ctx context.Context) (c conn, rest []byte, err error) // rest は、接続の手続きの後に届いたデータ
	timeout   time.Duration
	reconnect time.Duration
	name      string // つながっているときの表示

	ctx    context.Context
	cancel context.CancelFunc
	in     chan []byte // 読まないなら nil
	tap    func([]byte)

	mu    sync.Mutex
	link  *link // つながっていなければ nil
	state State
	msg   string
	lost  int64 // 捨てたバイト数
}

// start は、つなぎ始める。first は、もうつながっている最初の接続で、無ければ nil。
func (c *client) start(mode Mode, first conn) *client {
	c.ctx, c.cancel = context.WithCancel(context.Background())
	if mode != Write {
		c.in = make(chan []byte, 64)
	}
	go c.run(first)
	return c
}

func (c *client) set(l *link, s State, msg string) {
	c.mu.Lock()
	c.link, c.state, c.msg = l, s, msg
	c.mu.Unlock()
}

func (c *client) run(k conn) {
	for c.ctx.Err() == nil {
		var rest []byte
		var err error
		if k == nil {
			c.set(nil, Waiting, "connecting...")
			k, rest, err = c.connect(c.ctx)
		}
		if err == nil {
			l := newLink(k)
			c.set(l, Connected, c.name)
			stop := context.AfterFunc(c.ctx, func() { l.close(c.ctx.Err()) })
			if len(rest) > 0 && c.in != nil {
				select {
				case c.in <- rest:
				case <-l.done:
				}
			}
			l.receive(c.in, c.timeout)
			stop()
			err = l.err
			c.mu.Lock()
			c.lost += l.pending.Load() // 送信を待っていて、切れて失われた分
			c.mu.Unlock()
		}
		k = nil
		c.set(nil, Closed, err.Error())
		if sleep(c.ctx, c.reconnect) != nil {
			break
		}
	}
	c.set(nil, Closed, "")
}

func (c *client) read() (Chunk, error) {
	select {
	case b := <-c.in:
		if c.tap != nil {
			c.tap(b)
		}
		return Chunk{Data: b}, nil
	case <-c.ctx.Done():
		return Chunk{}, io.EOF
	}
}

func (c *client) write(b []byte) error {
	c.mu.Lock()
	l := c.link
	c.mu.Unlock()
	if l == nil {
		return errNotConnected
	}
	err := l.write(b)
	if err == errDropped {
		c.mu.Lock()
		c.lost += int64(len(b))
		c.mu.Unlock()
	}
	return err
}

func (c *client) writeWait(ctx context.Context, b []byte) error {
	c.mu.Lock()
	l := c.link
	c.mu.Unlock()
	if l == nil {
		return errNotConnected
	}
	return l.writeWait(ctx, b)
}

func (c *client) queued() (pending, dropped int64) {
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.link != nil {
		pending = c.link.pending.Load()
	}
	return pending, c.lost
}

func (c *client) status() (State, string) {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.state, c.msg
}

func (c *client) Close() error {
	c.cancel()
	return nil
}

func dial(ctx context.Context, addr string) (net.Conn, error) {
	d := net.Dialer{Timeout: dialTime}
	c, err := d.DialContext(ctx, "tcp", addr)
	if err != nil {
		var op *net.OpError
		if errors.As(err, &op) && op.Err != nil {
			err = op.Err
		}
		return nil, fmt.Errorf("connect error (%w)", err)
	}
	return c, nil
}

func openTCPClient(path string, mode Mode, o Options) (port, error) {
	a := parseAddress(path)
	if a.host == "" || a.port == "" {
		return nil, fmt.Errorf("address must be host:port: %q", path)
	}
	if err := checkPort(a.port, path); err != nil {
		return nil, err
	}
	addr := net.JoinHostPort(a.host, a.port)
	c := &client{reconnect: o.Reconnect, name: a.host}
	if mode == Read {
		c.timeout = o.Timeout
	}
	c.connect = func(ctx context.Context) (conn, []byte, error) {
		k, err := dial(ctx, addr)
		if err != nil {
			return nil, nil, err
		}
		return k, nil, nil
	}
	return c.start(mode, nil), nil
}

// server は、つないできた相手のすべてに書き、すべてから読む。
type server struct {
	l      net.Listener
	accept func(net.Conn) bool // 接続の手続き。断るなら false。nil なら手続きなし
	in     chan []byte         // 読まないなら nil
	done   chan struct{}
	once   sync.Once

	mu    sync.Mutex
	links map[*link]string // 相手のアドレス
	lost  int64            // 捨てたバイト数
}

func openServer(path string, mode Mode, accept func(net.Conn) bool) (*server, error) {
	a := parseAddress(path)
	if a.port == "" {
		return nil, fmt.Errorf("listening port must be :port: %q", path)
	}
	if err := checkPort(a.port, path); err != nil {
		return nil, err
	}
	l, err := net.Listen("tcp", ":"+a.port)
	if err != nil {
		return nil, fmt.Errorf("cannot listen on port %s: %w", a.port, err)
	}
	s := &server{l: l, accept: accept, done: make(chan struct{}), links: map[*link]string{}}
	if mode != Write {
		s.in = make(chan []byte, 64)
	}
	go s.run()
	return s, nil
}

func (s *server) run() {
	for {
		c, err := s.l.Accept()
		if err != nil {
			select {
			case <-s.done:
				return
			case <-time.After(100 * time.Millisecond): // 開けるファイルの数の不足など
				continue
			}
		}
		go s.serve(c)
	}
}

func (s *server) serve(c net.Conn) {
	if s.accept != nil && !s.accept(c) {
		c.Close()
		return
	}
	l := newLink(c)
	host, _, _ := net.SplitHostPort(c.RemoteAddr().String())
	s.mu.Lock()
	full := len(s.links) >= maxClients
	select {
	case <-s.done:
		full = true
	default:
	}
	if !full {
		s.links[l] = host
	}
	s.mu.Unlock()
	if full {
		l.close(nil)
		return
	}
	l.receive(s.in, 0)
	s.mu.Lock()
	delete(s.links, l)
	s.lost += l.pending.Load()
	s.mu.Unlock()
}

func (s *server) read() (Chunk, error) {
	select {
	case b := <-s.in:
		return Chunk{Data: b}, nil
	case <-s.done:
		return Chunk{}, io.EOF
	}
}

func (s *server) write(b []byte) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	err := errNotConnected
	for l := range s.links {
		if e := l.write(b); e == errDropped {
			s.lost += int64(len(b))
			l.close(e) // 遅い相手とは切り、続きから受け取り直してもらう
		} else if e == nil {
			err = nil
		}
	}
	return err
}

func (s *server) writeWait(ctx context.Context, b []byte) error {
	s.mu.Lock()
	links := slices.Collect(maps.Keys(s.links))
	s.mu.Unlock()
	err := errNotConnected
	for _, l := range links {
		if e := l.writeWait(ctx, b); e == nil {
			err = nil
		}
	}
	return err
}

func (s *server) queued() (pending, dropped int64) {
	s.mu.Lock()
	defer s.mu.Unlock()
	for l := range s.links {
		select {
		case <-l.done:
		default:
			pending += l.pending.Load()
		}
	}
	return pending, s.lost
}

func (s *server) status() (State, string) {
	s.mu.Lock()
	defer s.mu.Unlock()
	select {
	case <-s.done:
		return Closed, ""
	default:
	}
	switch len(s.links) {
	case 0:
		return Waiting, "waiting..."
	case 1:
		for _, h := range s.links {
			return Connected, h
		}
	}
	return Connected, fmt.Sprintf("%d clients", len(s.links))
}

func (s *server) Close() error {
	s.once.Do(func() {
		s.mu.Lock()
		defer s.mu.Unlock()
		close(s.done)
		s.l.Close()
		for l := range s.links {
			l.close(nil)
		}
	})
	return nil
}
