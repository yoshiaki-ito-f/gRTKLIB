// Package stream は、ファイル、TCP、UDP、NTRIP、シリアルの入出力を同じ形で扱う。パスの書き方は MALIB と同じ。
//
// 切れた接続は、間を空けてつなぎ直す。Write は待たない。相手が遅くて送れないデータは捨てる。
package stream

import (
	"context"
	"encoding/hex"
	"errors"
	"fmt"
	"os"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Mode は、読むか書くか。ファイルと UDP のほかは、Read でも書ける。Write では、届いたデータを捨てる。
type Mode int

const (
	Read Mode = iota
	Write
	ReadWrite // 送る相手から届いたデータも読む。受信が途絶えても切らない
)

// State は接続の状態。値は MALIB と同じ。
type State int

const (
	Failed    State = -1
	Closed    State = 0
	Waiting   State = 1
	Connected State = 2
	Active    State = 3 // つながっていて、直前までデータが流れている
)

// activeTime は、最後のデータから Active とみなす時間。
const activeTime = 200 * time.Millisecond

// blockSize は、一度に読む長さの上限(バイト)。
const blockSize = 32768

// Clock は、ファイルに記録する時刻の時計。再生では、再生中の時刻を返す。
type Clock interface {
	GPST() gtime.Time // ファイル名と時刻タグの見出しに使う
	Tick() int64      // 一定の速さで進む時刻(ms)。時刻タグに使う
}

// Options は、接続に共通の設定。
type Options struct {
	Clock      Clock
	Timeout    time.Duration // 受信が途絶えたとみなすまでの時間。0 なら待ち続ける
	Reconnect  time.Duration // つなぎ直すまでの時間
	Proxy      string        // NTRIP で使う中継の host:port
	SwapMargin float64       // ファイルを切り替える前後に、両方へ書く時間(s)
	Stdin      *os.File      // パスが空のファイルの代わりに読むもの。nil なら、空のパスは誤り
}

// Chunk は、一度に届いたデータ。
type Chunk struct {
	Data []byte
	// Time と Tick は、時刻タグのあるファイルで、記録したときの時刻(GPS時刻)と、再生の基準からの
	// 時間(ms)。ほかでは、Time がゼロ値になる。
	Time gtime.Time
	Tick int64
}

// port は、種類ごとの入出力。
type port interface {
	read() (Chunk, error) // データが届くまで待つ。終わりか Close で io.EOF を返す
	write(b []byte) error
	status() (State, string)
	Close() error
}

// Stream は、開いた1つの入出力。複数の goroutine から使える。
type Stream struct {
	kind config.StreamType
	port port

	mu      sync.Mutex
	in, out counter
	last    time.Time // 最後にデータが流れた時刻
}

// counter は、流れた量と速さを数える。
type counter struct {
	total, before int64
	rate          int // bps
	since         time.Time
}

func (c *counter) add(n int, now time.Time) {
	c.total += int64(n)
	c.update(now)
}

func (c *counter) update(now time.Time) {
	if c.since.IsZero() {
		c.since = now
	}
	if dt := now.Sub(c.since); dt >= time.Second {
		c.rate = int(float64(c.total-c.before) * 8 / dt.Seconds())
		c.since, c.before = now, c.total
	}
}

// Open は、種類 kind の入出力を path で開く。
func Open(kind config.StreamType, path string, mode Mode, o Options) (*Stream, error) {
	o.Reconnect = max(o.Reconnect, time.Second)
	if o.Timeout > 0 {
		o.Timeout = max(o.Timeout, time.Second)
	}
	var p port
	var err error
	switch kind {
	case config.StreamSerial:
		p, err = openSerial(path, mode, o)
	case config.StreamFile:
		if mode == Read {
			p, err = openReplay(path, o)
		} else {
			p, err = openRecorder(path, o)
		}
	case config.StreamUDPSvr:
		p, err = openUDPServer(path, mode)
	case config.StreamUDPCli:
		p, err = openUDPClient(path, mode)
	case config.StreamTCPSvr:
		p, err = openServer(path, mode, nil)
	case config.StreamTCPCli:
		p, err = openTCPClient(path, mode, o)
	case config.StreamNTRIPSvr, config.StreamNTRIPCli:
		p, err = openNTRIP(path, mode, o, kind == config.StreamNTRIPSvr)
	case config.StreamNTRIPCas:
		p, err = openCaster(path, mode)
	default:
		err = errors.New("unsupported stream type")
	}
	if err != nil {
		return nil, err
	}
	return &Stream{kind: kind, port: p}, nil
}

// Kind は種類を返す。
func (s *Stream) Kind() config.StreamType { return s.kind }

func (s *Stream) count(c *counter, n int) {
	s.mu.Lock()
	defer s.mu.Unlock()
	now := time.Now()
	if c.add(n, now); n > 0 {
		s.last = now
	}
}

// Read は、データが届くまで待って返す。ファイルの終わりか Close で io.EOF を返す。
func (s *Stream) Read() (Chunk, error) {
	c, err := s.port.read()
	s.count(&s.in, len(c.Data))
	return c, err
}

// Write は b を書く。つながっていないか、送信が間に合わなければ、b は捨てられる。
func (s *Stream) Write(b []byte) error {
	if len(b) == 0 {
		return nil
	}
	err := s.port.write(b)
	if err == nil {
		s.count(&s.out, len(b))
	}
	return err
}

// queue は、送信を待つデータを持つ入出力。
type queue interface {
	writeWait(ctx context.Context, b []byte) error
	queued() (pending, dropped int64)
}

// WriteWait は、送信が間に合わなければ、空きができるまで待って b を書く。つながっていなければ待たずに
// 捨てる。
func (s *Stream) WriteWait(ctx context.Context, b []byte) error {
	q, ok := s.port.(queue)
	if !ok || len(b) == 0 {
		return s.Write(b)
	}
	err := q.writeWait(ctx, b)
	if err == nil {
		s.count(&s.out, len(b))
	}
	return err
}

// Flush は、書いたデータを送り終わるまで待つ。
func (s *Stream) Flush(ctx context.Context) error {
	q, ok := s.port.(queue)
	if !ok {
		return nil
	}
	for {
		if n, _ := q.queued(); n == 0 {
			return nil
		}
		if err := sleep(ctx, 5*time.Millisecond); err != nil {
			return err
		}
	}
}

// Close は閉じる。待っている Read は終わる。
func (s *Stream) Close() error { return s.port.Close() }

// Status は、状態と流れた量。
type Status struct {
	State         State
	Message       string
	In, Out       int64 // バイト
	InBPS, OutBPS int
	Dropped       int64 // 送信が間に合わないか、待つ間に切れて、送れなかったバイト数
}

// Status は、いまの状態を返す。
func (s *Stream) Status() Status {
	state, msg := s.port.status()
	s.mu.Lock()
	defer s.mu.Unlock()
	now := time.Now()
	s.in.update(now)
	s.out.update(now)
	if state == Connected && !s.last.IsZero() && now.Sub(s.last) <= activeTime {
		state = Active
	}
	var dropped int64
	if q, ok := s.port.(queue); ok {
		_, dropped = q.queued()
	}
	return Status{state, msg, s.in.total, s.out.total, s.in.rate, s.out.rate, dropped}
}

// CheckCommand は、SendCommand で送れない命令があれば、誤りを返す。
func CheckCommand(text string) error {
	for line := range strings.Lines(text) {
		name, ok := strings.CutPrefix(strings.TrimRight(line, "\r\n"), "!")
		if name, _, _ = strings.Cut(name, " "); ok && name != "WAIT" && name != "BRATE" && name != "HEX" {
			return fmt.Errorf("unsupported command: !%s", name)
		}
	}
	return nil
}

// SendCommand は、受信機への命令を1行ずつ送る。# で始まる行は読み飛ばす。!WAIT ms は待ち、!HEX は
// 16進のバイト列を送り、!BRATE はシリアルの速さを変える。
func (s *Stream) SendCommand(ctx context.Context, text string) error {
	wait := func(ms int) { _ = sleep(ctx, time.Duration(ms)*time.Millisecond) }
	for _, line := range strings.FieldsFunc(text, func(r rune) bool { return r == '\r' || r == '\n' }) {
		if ctx.Err() != nil {
			return ctx.Err()
		}
		if line[0] == '#' {
			continue
		}
		if line[0] != '!' {
			if err := s.Write([]byte(line + "\r\n")); err != nil {
				return err
			}
			continue
		}
		name, arg, _ := strings.Cut(line[1:], " ")
		arg = strings.TrimSpace(arg)
		switch name {
		case "WAIT":
			ms, err := strconv.Atoi(arg)
			if err != nil {
				ms = 100
			}
			wait(min(ms, 3000))
		case "BRATE":
			rate, err := strconv.Atoi(arg)
			if err != nil {
				return fmt.Errorf("!BRATE: invalid value %q", arg)
			}
			if p, ok := s.port.(interface{ setRate(int) error }); ok {
				if err := p.setRate(rate); err != nil {
					return err
				}
				wait(500)
			}
		case "HEX":
			var b []byte
			for _, f := range strings.Fields(arg) {
				if len(f) == 1 {
					f = "0" + f
				}
				v, err := hex.DecodeString(f)
				if err != nil {
					return fmt.Errorf("!HEX: invalid value %q", f)
				}
				b = append(b, v...)
			}
			if err := s.Write(b); err != nil {
				return err
			}
		default: // !UBX など、対応していない受信機の命令
			return fmt.Errorf("unsupported command: !%s", name)
		}
	}
	return nil
}

// sleep は、d だけ待つ。ctx が終われば、すぐに誤りを返す。
func sleep(ctx context.Context, d time.Duration) error {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-t.C:
		return nil
	}
}

var errReadOnly = errors.New("cannot write to a file opened for reading")

// errDropped は、送れずに捨てたことを示す。
var errDropped = errors.New("data dropped because sending is too slow")

var errNotConnected = errors.New("not connected")
