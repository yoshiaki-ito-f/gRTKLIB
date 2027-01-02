// Package console は、rtkrcv の測位を端末と telnet から操作する。
package console

import (
	"bytes"
	"context"
	"errors"
	"fmt"
	"io"
	"net"
	"os"
	"strings"
	"sync"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/rtserver"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// maxConsoles は、telnet で同時に使える数。
const maxConsoles = 31

// App は、rtkrcv の1つの実行。複数の端末から同時に使える。
type App struct {
	Program     string
	ConfigPath  string // load と save で、ファイルを省いたときに使う
	Options     rtserver.Options
	MonitorPort int

	mu       sync.Mutex // 設定と測位の開始、停止
	cfg      *config.Config
	modified map[string]bool // 始め直すまで効かない、変えた項目
	server   *rtserver.Server
	running  bool

	shutdown context.CancelFunc
	tasks    sync.WaitGroup // 端末の受け付け
}

// NewApp は、設定 cfg の App を作る。o の Config と Message は使わない。
func NewApp(program, path string, cfg *config.Config, o rtserver.Options) *App {
	return &App{Program: program, ConfigPath: path, cfg: cfg, Options: o, modified: map[string]bool{}}
}

var errRunning = errors.New("already running")

// Start は、いまの設定で測位を始める。問題は w に書く。
func (a *App) Start(w io.Writer) error {
	a.mu.Lock()
	defer a.mu.Unlock()
	if a.isRunning() {
		return errRunning
	}
	if a.running { // 自分で終わった測位の後始末
		_ = a.server.Stop()
		a.running = false
	}
	o := a.Options
	o.Config, o.Message = a.cfg, w
	s, err := rtserver.Start(o)
	if err != nil {
		return err
	}
	a.server, a.running = s, true
	clear(a.modified)
	return nil
}

func (a *App) isRunning() bool {
	if !a.running {
		return false
	}
	select {
	case <-a.server.Done():
		return false
	default:
		return true
	}
}

// Stop は、測位を止める。測位していなければ false を返す。
func (a *App) Stop() (bool, error) {
	a.mu.Lock()
	defer a.mu.Unlock()
	if !a.running {
		return false, nil
	}
	a.running = false
	return true, a.server.Stop()
}

// state は、最後の測位と、測位中かどうかと、いまの設定を返す。
func (a *App) state() (s *rtserver.Server, running bool, c config.Config) {
	a.mu.Lock()
	defer a.mu.Unlock()
	return a.server, a.isRunning(), *a.cfg
}

// Done は、測位が終わると閉じる。測位していなければ nil。
func (a *App) Done() <-chan struct{} {
	a.mu.Lock()
	defer a.mu.Unlock()
	if a.server == nil {
		return nil
	}
	return a.server.Done()
}

// Run は、ctx が終わるか shutdown の命令があるまで、端末を受け付ける。listener が nil なら、端末
// device を使う。
func (a *App) Run(ctx context.Context, listener net.Listener, device string) error {
	ctx, a.shutdown = context.WithCancel(ctx)
	defer a.shutdown()
	if listener == nil {
		t, err := openTTY(device)
		if err != nil {
			return fmt.Errorf("cannot open terminal: %w", err)
		}
		a.serve(ctx, newTerminal(t, false))
	} else {
		go a.accept(ctx, listener)
	}
	<-ctx.Done()
	if listener != nil {
		listener.Close()
	}
	a.tasks.Wait()
	return nil
}

func (a *App) accept(ctx context.Context, l net.Listener) {
	slots := make(chan struct{}, maxConsoles)
	for {
		c, err := l.Accept()
		if err != nil {
			if ctx.Err() != nil || errors.Is(err, net.ErrClosed) {
				return
			}
			time.Sleep(100 * time.Millisecond) // ファイル記述子の不足など
			continue
		}
		select {
		case slots <- struct{}{}:
			done := a.serve(ctx, newTerminal(deadlineConn{c}, true))
			go func() { <-done; <-slots }()
		default:
			c.Close()
		}
	}
}

// deadlineConn は、読まない相手への書き込みで、いつまでも待たないようにする。
type deadlineConn struct{ net.Conn }

func (c deadlineConn) Write(b []byte) (int, error) {
	_ = c.SetWriteDeadline(time.Now().Add(10 * time.Second))
	return c.Conn.Write(b)
}

// serve は、1つの端末の受け付けを始める。返すチャネルは、終わると閉じる。
func (a *App) serve(ctx context.Context, t *terminal) <-chan struct{} {
	done := make(chan struct{})
	a.tasks.Go(func() {
		defer close(done)
		stop := context.AfterFunc(ctx, t.close)
		defer stop()
		defer t.close()
		defer t.closeLog()
		(&session{App: a, terminal: t}).run()
	})
	return done
}

// monitorFarewell は、モニターの接続を閉じる前に送る、MALIB と同じ合図。
const monitorFarewell = "$_DISCONNECT\r\n"

// OpenMonitor は、解を送るモニターのポートを開き、つながりを保つために1秒ごとに CR を送る。返す関数で閉じる。
func OpenMonitor(port int) (*stream.Stream, func(), error) {
	s, err := stream.Open(config.StreamTCPSvr, fmt.Sprintf(":%d", port), stream.Write, stream.Options{})
	if err != nil {
		return nil, nil, err
	}
	stop, done := make(chan struct{}), make(chan struct{})
	go func() {
		defer close(done)
		t := time.NewTicker(time.Second)
		defer t.Stop()
		for {
			select {
			case <-t.C:
				_ = s.Write([]byte("\r"))
			case <-stop:
				return
			}
		}
	}()
	return s, func() {
		close(stop)
		<-done
		if s.Write([]byte(monitorFarewell)) == nil {
			time.Sleep(time.Second) // 相手が読んで切るのを待つ
		}
		s.Close()
	}, nil
}

// load は、共通の項目を既定値に戻してから、ファイルの設定を読む。
func (a *App) load(path string) ([]config.Warning, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	defer f.Close()
	a.mu.Lock()
	defer a.mu.Unlock()
	c := *a.cfg
	c.ResetCommon()
	w, err := c.Read(f, path, config.Rtkrcv)
	if err == nil {
		a.cfg = &c
	}
	return w, err
}

// save は、いまの設定をファイルに書く。
func (a *App) save(path string) error {
	var b bytes.Buffer
	_, _, c := a.state()
	now := gtime.UTCToGPS(gtime.SystemClock{}.Now())
	if err := c.Write(&b, fmt.Sprintf("rtkrcv options (%s, %s)", now.Format(0), a.Program), config.Rtkrcv); err != nil {
		return err
	}
	return os.WriteFile(path, b.Bytes(), 0o600) // 接続先のパスワードを含む
}

// findItem は、名前が一致するか、名前に s を含む最初の項目を返す。
func findItem(s string) *config.Item {
	if it, ok := config.Lookup(s); ok {
		return it
	}
	for _, it := range config.Items() {
		if strings.Contains(it.Name, s) {
			return it
		}
	}
	return nil
}

func (a *App) set(name, value string) error {
	a.mu.Lock()
	defer a.mu.Unlock()
	c := *a.cfg
	if err := c.Set(name, value); err != nil {
		return err
	}
	a.cfg = &c
	if !strings.HasPrefix(name, "console") {
		a.modified[name] = true
	}
	return nil
}
