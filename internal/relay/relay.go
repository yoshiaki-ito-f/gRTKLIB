// Package relay は、1つの入力に届いたデータを、いくつかの出力へ、そのままか RTCM3 に変換して渡す。
//
// 届いたデータは、1つの goroutine が届いた順に処理する。送信は出力ごとの待ち行列で行うので、遅い
// 相手がいても、ほかの出力は待たされない。
package relay

import (
	"context"
	"errors"
	"fmt"
	"io"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/command"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/convert"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/eventlog"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

const (
	pollInterval = 100 * time.Millisecond // 定期の処理を行う間隔
	queueLen     = 64                     // 処理を待つデータの数の上限。あふれる分は、読む側が待つ
	stopTimeout  = 5 * time.Second        // 終わりの命令や、ファイルの残りを送る時間の上限
	flushTimeout = time.Second            // 止めるときに、残りのデータを送る時間の上限
	minNMEA      = time.Second            // GGA を送る間隔の下限
	nmeaSats     = 10                     // GGA に書く衛星の数。0 だと受け付けないキャスターがある
)

// Endpoint は、1つの入出力。
type Endpoint struct {
	Type     config.StreamType
	Path     string            // ファイルで空なら、標準入力か標準出力
	Log      string            // 入力では受信したデータ、出力では相手から返ったデータを記録するファイル。空なら記録しない
	Commands command.File      // 受信機への命令
	Convert  []convert.Message // 出力で、変換して送るメッセージ。空なら、届いたデータをそのまま送る
}

// Options は、中継の設定。
type Options struct {
	Input     Endpoint
	Outputs   []Endpoint
	Stream    stream.Options  // Clock は使わない
	NMEA      time.Duration   // 入力の相手に GGA を送る間隔。0 なら送らない
	Position  coord.ECEF      // GGA に書く位置
	Convert   convert.Options // 変換の設定。Virtual、Write、Warn は使わない
	RelayBack int             // 返ったデータを入力の相手へ送る出力の番号(1から)。0 なら送らない
	Virtual   bool            // 入力のファイルを、記録した間隔を待たずに最後まで処理して終わる
	Log       *eventlog.Log
}

// packet は、1つの入出力から届いたデータ。index は、入力が 0、出力が1から。
type packet struct {
	index int
	stream.Chunk
}

// Server は、動いている中継。
type Server struct {
	opt      Options
	ends     []Endpoint // 先頭が入力、続きが出力
	streams  []*stream.Stream
	logs     []*stream.Stream // 記録しないなら nil
	commands []chan string    // 送信を待つ定期の命令
	shown    []string         // 前に知らせた状態
	clock    *clock
	convert  *convert.Converter // 変換する出力が無ければ nil
	unpaced  bool               // 入力が、すぐに読み終わるファイル

	ctx    context.Context
	cancel context.CancelFunc
	in     chan packet // 入力の終わりで閉じる
	back   chan packet
	wait   sync.WaitGroup
	done   chan struct{}
	stop   sync.Once
	err    error // done が閉じた後に読む
}

// Check は、始める前に分かる問題をすべて r に知らせる。
func Check(o *Options, r *auxdata.Report) {
	name := func(i int) string {
		if i == 0 {
			return "input"
		}
		return fmt.Sprintf("output%d", i)
	}
	ends := append([]Endpoint{o.Input}, o.Outputs...)
	now := systemGPST()
	used := map[string]string{} // ファイルの名前と、それを使うもの
	file := func(what, path string) {
		key := "-" // 標準出力
		if n := stream.FileName(path); n != "" {
			key = identity(paths.Replace(n, now))
		}
		if by, ok := used[key]; ok {
			r.Errorf("%s uses the same file as %s: %s", what, by, path)
			return
		}
		used[key] = what
	}
	for i, e := range ends {
		switch e.Type {
		case config.StreamFile:
			if i > 0 {
				file(name(i), e.Path)
				break
			}
			n := paths.Replace(stream.FileName(e.Path), now)
			if n == "" {
				break
			}
			if st, err := os.Stat(n); err != nil {
				r.Errorf("cannot open input file: %v", err)
			} else if st.IsDir() {
				r.Errorf("input is a directory: %s", n)
			} else {
				used[identity(n)] = "input"
			}
		case config.StreamNTRIPSvr, config.StreamNTRIPCas, config.StreamUDPCli:
			if i == 0 && e.Type == config.StreamUDPCli {
				r.Errorf("udpcli is only for output")
			} else if i == 0 {
				r.Errorf("ntrips and ntripc are only for output")
			}
		case config.StreamUDPSvr:
			if i > 0 {
				r.Errorf("%s: udpsvr is only for input", name(i))
			}
		}
		texts := []string{e.Commands.Start, e.Commands.Stop}
		for _, p := range e.Commands.Periodic {
			texts = append(texts, p.Text)
		}
		for _, t := range texts {
			if err := stream.CheckCommand(t); err != nil {
				r.Errorf("%s command file: %v", name(i), err)
			}
		}
	}
	for i, e := range ends {
		if e.Log == "" {
			continue
		}
		if e.Type == config.StreamFile {
			r.Warnf("log of %s is ignored because it is a file: %s", name(i), e.Log)
			continue
		}
		file(name(i)+" log", e.Log)
	}
	for i, e := range o.Outputs {
		if len(e.Convert) > 0 && !convert.Supported(o.Convert.Format) {
			r.Errorf("output%d: format conversion needs the input format #rtcm3 or #binex", i+1)
		}
	}
	if o.Virtual && o.Input.Type != config.StreamFile {
		r.Errorf("-virtual needs a file input")
	}
	if o.RelayBack < 0 || o.RelayBack > len(o.Outputs) {
		r.Errorf("no such output to relay back: %d", o.RelayBack)
	}
}

// identity は、同じファイルかどうかを比べるための名前を返す。
func identity(name string) string {
	if p, err := filepath.EvalSymlinks(name); err == nil {
		name = p
	}
	if p, err := filepath.Abs(name); err == nil {
		name = p
	}
	return filepath.Clean(name)
}

// Start は、すべての入出力を開いて、中継を始める。Check で誤りの無かった設定を渡すこと。
func Start(o Options, r *auxdata.Report) (*Server, error) {
	if o.Log == nil {
		o.Log = eventlog.New(nil, 0)
	}
	if o.NMEA > 0 {
		o.NMEA = max(o.NMEA, minNMEA)
	}
	ends := append([]Endpoint{o.Input}, o.Outputs...)
	n := len(ends)
	s := &Server{opt: o, ends: ends, streams: make([]*stream.Stream, n), logs: make([]*stream.Stream, n), commands: make([]chan string, n),
		shown: make([]string, n), clock: &clock{began: time.Now()}, in: make(chan packet, queueLen), back: make(chan packet, queueLen), done: make(chan struct{})}
	s.ctx, s.cancel = context.WithCancel(context.Background())
	so := o.Stream
	so.Clock = s.clock
	for i, e := range ends {
		mode := stream.ReadWrite
		switch {
		case i == 0:
			mode = stream.Read
		case e.Type == config.StreamFile:
			mode = stream.Write
		}
		st, err := stream.Open(e.Type, e.Path, mode, so)
		if err != nil {
			// 誤りの説明にはパスを含むことがある。
			text := strings.ReplaceAll(err.Error(), e.Path, stream.HidePassword(e.Path))
			r.Errorf("cannot open %s: %s", s.name(i), text)
			if i == 0 {
				break // 出力のファイルを空にしない
			}
			continue
		}
		s.streams[i] = st
		if i == 0 {
			s.prepare()
		}
	}
	for i, e := range ends {
		if e.Log == "" || e.Type == config.StreamFile || r.Errors > 0 {
			continue
		}
		var err error
		if s.logs[i], err = stream.Open(config.StreamFile, e.Log, stream.Write, so); err != nil {
			r.Errorf("cannot open %s log: %v", s.name(i), err)
		}
	}
	if err := r.Err(); err != nil {
		s.cancel()
		_ = s.close()
		return nil, err
	}
	for i := range ends {
		s.commands[i] = make(chan string, 1)
		s.wait.Go(func() { s.command(i) })
		if t := ends[i].Type; i > 0 && t != config.StreamFile && t != config.StreamUDPCli {
			s.wait.Go(func() { s.receive(i) })
		}
	}
	go s.read()
	go s.run()
	return s, nil
}

// prepare は、開いた入力に合わせて、時計と読み方を決める。
func (s *Server) prepare() {
	in := s.streams[0]
	start, tagged := in.StartTime()
	if s.opt.Virtual && tagged {
		first, _, _ := in.Recorded()
		s.clock.set(start, int64(start.Sub(first)*1000+0.5))
	}
	s.unpaced = in.Kind() == config.StreamFile && (s.opt.Virtual || !tagged && s.ends[0].Path != "")

	var list [][]convert.Message
	used := false
	for i := range s.ends[1:] {
		list = append(list, s.ends[i+1].Convert)
		used = used || len(list[i]) > 0
	}
	if !used {
		return
	}
	o := s.opt.Convert
	if o.Time.IsZero() {
		o.Time = s.recorded(start, tagged)
	}
	o.Virtual = s.opt.Virtual
	o.Write = func(i int, msg []byte) { s.write(i+1, msg) }
	o.Warn = func(format string, a ...any) { s.logf(eventlog.Warning, format, a...) }
	s.convert = convert.New(o, list)
}

// recorded は、入力のファイルを記録した、おおよその時刻を返す。週番号の無い形式を解読する基準にするので、
// 古い記録でも、計算機の時計に左右されない。分からなければゼロ値。
func (s *Server) recorded(start gtime.Time, tagged bool) gtime.Time {
	if tagged {
		return start
	}
	name := stream.FileName(s.ends[0].Path)
	if s.ends[0].Type != config.StreamFile || name == "" {
		return gtime.Time{}
	}
	st, err := os.Stat(paths.Replace(name, systemGPST()))
	if err != nil {
		return gtime.Time{}
	}
	return gtime.UTCToGPS(gtime.Time{Sec: st.ModTime().Unix()})
}

func (s *Server) name(i int) string {
	if i == 0 {
		return "input"
	}
	return fmt.Sprintf("output%d", i)
}

func (s *Server) logf(level eventlog.Level, format string, a ...any) {
	s.opt.Log.Printf(level, s.clock.GPST().Format(0), format, a...)
}

// read は、入力を終わりまで読む。標準入力は、閉じても読むのをやめられないことがあるので、終わりを
// 待ってはならない。
func (s *Server) read() {
	defer close(s.in)
	if s.unpaced {
		s.connected()
	}
	for {
		var c stream.Chunk
		var err error
		if s.opt.Virtual {
			c, err = s.streams[0].Next()
			c.Data = append([]byte(nil), c.Data...) // 次に読むまでしか使えない
		} else {
			c, err = s.streams[0].Read()
		}
		if err != nil {
			if err != io.EOF && s.ctx.Err() == nil {
				s.logf(eventlog.Error, "cannot read input: %v", err)
			}
			return
		}
		select {
		case s.in <- packet{0, c}:
		case <-s.ctx.Done():
			return
		}
	}
}

// connected は、すべての出力がつながるまで、一定の時間だけ待つ。すぐに読み終わるファイルを、相手が
// つながる前に捨ててしまわないためである。
func (s *Server) connected() {
	ctx, cancel := context.WithTimeout(s.ctx, max(s.opt.Stream.Timeout, time.Second))
	defer cancel()
	for i := 1; i < len(s.streams); i++ {
		for s.streams[i].Status().State == stream.Waiting || s.streams[i].Status().State == stream.Closed {
			if !sleep(ctx, 10*time.Millisecond) {
				if s.ctx.Err() == nil {
					s.logf(eventlog.Warning, "%s is not connected; started without it", s.name(i))
				}
				break
			}
		}
	}
}

// receive は、出力の相手から返ったデータを読む。
func (s *Server) receive(i int) {
	for {
		c, err := s.streams[i].Read()
		if err != nil {
			return
		}
		select {
		case s.back <- packet{i, c}:
		case <-s.ctx.Done():
			return
		}
	}
}

// command は、つながってから始めの命令を送り、その後は定期の命令を送る。
func (s *Server) command(i int) {
	st, c := s.streams[i], &s.ends[i].Commands
	if c.Start == "" && len(c.Periodic) == 0 {
		return
	}
	for st.Status().State < stream.Connected {
		if !sleep(s.ctx, 10*time.Millisecond) {
			return
		}
	}
	send := func(what, text string) {
		if err := st.SendCommand(s.ctx, text); err != nil && s.ctx.Err() == nil {
			s.logf(eventlog.Warning, "cannot send %s command to %s: %v", what, s.name(i), err)
		}
	}
	send("start", c.Start)
	for {
		select {
		case text := <-s.commands[i]:
			send("periodic", text)
		case <-s.ctx.Done():
			return
		}
	}
}

func (s *Server) run() {
	defer close(s.done)
	ticker := time.NewTicker(pollInterval)
	defer ticker.Stop()
	gga := solution.NewWriter(config.Default().Output, nil)
	var nextGGA time.Time
	in := s.in
loop:
	for {
		select {
		case p, ok := <-in:
			if ok {
				s.forward(p)
				continue
			}
			if in = nil; s.opt.Virtual && s.ctx.Err() == nil {
				s.flush(stopTimeout)
				break loop
			}
		case p := <-s.back:
			if p.index == s.opt.RelayBack {
				_ = s.streams[0].Write(p.Data) // 失敗は、ストリームの状態に残る
			}
			s.record(p)
		case now := <-ticker.C:
			s.poll()
			if s.opt.NMEA > 0 && !now.Before(nextGGA) && s.streams[0].Status().State >= stream.Connected {
				nextGGA = now.Add(s.opt.NMEA)
				_ = s.streams[0].Write(gga.AppendGGA(nil, &solution.Solution{Status: solution.Single, Time: s.clock.GPST(), Pos: s.opt.Position, NumSat: nmeaSats}))
			}
		case <-s.ctx.Done():
			break loop
		}
	}
	s.cancel()
	if err := s.close(); s.err == nil {
		s.err = err
	}
	s.wait.Wait()
}

// forward は、入力に届いたデータを、すべての出力へ渡す。
func (s *Server) forward(p packet) {
	if s.opt.Virtual && !p.Time.IsZero() {
		s.clock.set(p.Time, p.Tick)
	}
	for i := 1; i < len(s.streams); i++ {
		if len(s.ends[i].Convert) == 0 {
			s.write(i, p.Data)
		}
	}
	s.record(p)
	if s.convert != nil {
		s.convert.Feed(p.Data, s.seconds())
	}
}

// seconds は、始めてからの時間(s)を返す。
func (s *Server) seconds() float64 { return float64(s.clock.sinceStart()) * 0.001 }

// write は、番号 i の出力に b を書く。送信が間に合わなければ、b の全体を捨てる。
func (s *Server) write(i int, b []byte) {
	var err error
	if s.unpaced {
		err = s.streams[i].WriteWait(s.ctx, b)
	} else {
		err = s.streams[i].Write(b)
	}
	if err != nil && s.ends[i].Type == config.StreamFile {
		s.failed(s.name(i), err)
	}
}

// record は、届いたデータを記録する。
func (s *Server) record(p packet) {
	if l := s.logs[p.index]; l != nil {
		if err := l.Write(p.Data); err != nil {
			s.failed(s.name(p.index)+" log", err)
		}
	}
}

// failed は、ファイルに書けなかったことを知らせる。同じ原因で続くので、最初の1度だけにする。
func (s *Server) failed(what string, err error) {
	if s.err == nil {
		s.err = fmt.Errorf("cannot write %s: %w", what, err)
		s.logf(eventlog.Error, "%v", s.err)
	}
}

// poll は、定期の命令を送り、状態が変わっていれば知らせる。
func (s *Server) poll() {
	if s.convert != nil {
		s.convert.Cycle(s.seconds())
	}
	tick := s.clock.sinceStart()
	for i := range s.ends {
		for j := range s.ends[i].Commands.Periodic {
			if c := &s.ends[i].Commands.Periodic[j]; tick >= c.Next {
				select {
				case s.commands[i] <- c.Text:
					c.Next = tick + c.Period
				default: // 前の命令を送っている。次の機会に送る
				}
			}
		}
		st := s.streams[i].Status()
		text := st.Message
		if st.Dropped > 0 {
			text += " (data dropped)"
		}
		if text != s.shown[i] && s.ends[i].Type != config.StreamFile {
			if s.shown[i] = text; text != "" {
				s.logf(eventlog.Info, "%s: %s", s.name(i), text)
			}
		}
	}
}

// flush は、書いたデータを送り終わるまで待つ。
func (s *Server) flush(limit time.Duration) {
	ctx, cancel := context.WithTimeout(s.ctx, limit)
	defer cancel()
	for i := 1; i < len(s.streams); i++ {
		if err := s.streams[i].Flush(ctx); err != nil && s.ctx.Err() == nil {
			s.logf(eventlog.Warning, "%s did not receive all data", s.name(i))
			if s.err == nil {
				s.err = fmt.Errorf("%s did not receive all data", s.name(i))
			}
		}
	}
}

func (s *Server) close() error {
	var err error
	for _, list := range [2][]*stream.Stream{s.streams, s.logs} {
		for _, st := range list {
			if st != nil {
				err = errors.Join(err, st.Close())
			}
		}
	}
	return err
}

// Done は、中継が終わると閉じる。
func (s *Server) Done() <-chan struct{} { return s.done }

// Stop は、終わりの命令を送ってから、中継を止める。出力のファイルに書けなかったときは、誤りを返す。
func (s *Server) Stop() error {
	s.stop.Do(func() {
		ctx, cancel := context.WithTimeout(s.ctx, stopTimeout)
		var wait sync.WaitGroup
		for i, st := range s.streams {
			if c := s.ends[i].Commands.Stop; c != "" && st.Status().State >= stream.Connected {
				wait.Go(func() {
					err := st.SendCommand(ctx, c)
					if err == nil {
						err = st.Flush(ctx)
					}
					if err != nil && s.ctx.Err() == nil {
						s.logf(eventlog.Warning, "cannot send stop command to %s: %v", s.name(i), err)
					}
				})
			}
		}
		wait.Wait()
		cancel()
		ctx, cancel = context.WithTimeout(s.ctx, flushTimeout)
		for _, st := range s.streams[1:] {
			_ = st.Flush(ctx)
		}
		cancel()
		s.cancel()
		<-s.done
	})
	return s.err
}

// Status は、入力と出力の状態を、入力を先頭にして返す。
func (s *Server) Status() []stream.Status {
	list := make([]stream.Status, len(s.streams))
	for i, st := range s.streams {
		list[i] = st.Status()
	}
	return list
}

// sleep は d だけ待つ。ctx が終われば、すぐに false を返す。
func sleep(ctx context.Context, d time.Duration) bool {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return false
	case <-t.C:
		return true
	}
}

func systemGPST() gtime.Time { return gtime.UTCToGPS(gtime.SystemClock{}.Now()) }

// clock は、ファイル名と時刻タグに使う時計。時刻タグのある記録を待たずに処理するときは、記録した
// ときの時刻を返す。
type clock struct {
	began time.Time

	mu   sync.Mutex
	time gtime.Time // ゼロ値なら、計算機の時計を使う
	tick int64
}

func (c *clock) set(t gtime.Time, tick int64) {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.time, c.tick = t, tick
}

func (c *clock) GPST() gtime.Time {
	c.mu.Lock()
	defer c.mu.Unlock()
	if !c.time.IsZero() {
		return c.time
	}
	return systemGPST()
}

func (c *clock) Tick() int64 {
	c.mu.Lock()
	defer c.mu.Unlock()
	if !c.time.IsZero() {
		return c.tick
	}
	return c.sinceStart()
}

func (c *clock) sinceStart() int64 { return time.Since(c.began).Milliseconds() }
