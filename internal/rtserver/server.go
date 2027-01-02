// Package rtserver は、届いた観測と補正を、届いた順に解読して測位する。
//
// 入力ごとの goroutine が読んだデータを1つの goroutine に集め、解読、航法データの更新、測位を順に
// 行う。同じデータが同じ順で届けば、結果は必ず同じになる。表示する側には、書き換わらない写しを渡す。
package rtserver

import (
	"bufio"
	"context"
	"errors"
	"fmt"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/command"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/ppp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/spp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// 入力の番号。3番目と4番目は補正情報。
const (
	rover = iota
	base
)

const (
	numInputs  = 4
	numOutputs = 2
	// statusInterval は、表示用の写しを作る間隔の下限。
	statusInterval = 100 * time.Millisecond
	// maxSolutions は、表示するまで残す解の数。
	maxSolutions = 256
	// stopTimeout は、終わりの命令を送る時間の上限。
	stopTimeout = 5 * time.Second
	// maxBehind は、前の時刻の観測がこの数だけ続いたら、時刻が戻ったとみなす。
	maxBehind = 10
)

// Keep は、停止して始め直しても引き継ぐもの。
type Keep struct {
	Nav       *navstore.Live
	Base      coord.ECEF // 基準局の単独測位の平均
	BaseCount int
}

// NewKeep は、何も受けていない Keep を作る。
func NewKeep() *Keep { return &Keep{Nav: navstore.NewLive()} }

// Options は、測位の指定。
type Options struct {
	Config  *config.Config
	Station string // 観測点の名前
	// StatPath と StatLevel は、統計のファイルとその詳しさ。0 なら書かない。
	StatPath    string
	StatLevel   config.StatLevel
	FilterLevel int        // PPP の状態の記録(file-pppkf)の詳しさ。0 なら書かない
	Start       gtime.Time // 週を決める基準の時刻。ゼロ値なら、ファイルの記録の始まりか現在の時刻
	IgnoreSync  bool       // 時刻タグのあるファイルを、互いに合わせない
	Virtual     bool       // 記録したファイルを、待たずに記録の順に処理する
	Monitor     *stream.Stream
	Log         *Log
	Keep        *Keep
	Message     io.Writer // 始めるときと止めるときの知らせを書く
}

// Server は、実行中の測位処理。
type Server struct {
	opt  Options
	cfg  *config.Config
	keep *Keep
	log  *Log

	clock   *clock
	data    *auxdata.Data
	period  auxdata.Span
	session *engine.Session
	single  *spp.Solver // 基準局の単独測位

	streams  [numInputs]*stream.Stream
	logs     [numInputs]*stream.Stream
	inputs   []*input
	outputs  [numOutputs]output
	monitor  output
	stat     *statFile
	kf       *bufio.Writer
	kfFile   *os.File
	recorder *ppp.Recorder
	commands [numInputs]chan string
	files    [numInputs]command.File

	ctx    context.Context
	cancel context.CancelFunc
	wait   sync.WaitGroup // 命令を送る goroutine
	done   chan struct{}
	err    error
	stop   sync.Once

	// ここからは、処理の goroutine だけが使う。
	obs        [2][]gnss.Observation // ローバーと基準局の、最後のエポック
	base       coord.ECEF
	last       *engine.Result // 直前の結果。次の測位で上書きされる
	interval   float64
	cost       time.Duration
	epochs     int
	skipped    int
	behind     int    // 前の時刻の観測が続いた数
	reason     string // 知らせてある、解が無い理由
	biasPaths  string // 読んであるバイアスのファイル
	tagged     bool   // 記録したときの時刻が分かる入力がある
	nextNull   int64
	nextNMEA   int64
	dirty      bool
	published  time.Time
	publishAll bool
	buf        []byte

	began     time.Time
	status    atomic.Pointer[Status]
	solutions struct {
		sync.Mutex
		list []Located
	}
}

// Start は、入力を調べてから測位を始める。問題があれば、内容を Message に書いて誤りを返す。
func Start(o Options) (*Server, error) {
	if o.Keep == nil {
		o.Keep = NewKeep()
	}
	if o.Message == nil {
		o.Message = io.Discard
	}
	cfg := *o.Config
	s := &Server{opt: o, cfg: &cfg, keep: o.Keep, log: o.Log, done: make(chan struct{}), began: time.Now()}
	r := &auxdata.Report{W: o.Message}
	if err := s.check(r); err != nil {
		return nil, err
	}
	s.clock = &clock{virtual: o.Virtual, began: s.began, time: systemGPST()}
	if !o.Start.IsZero() {
		s.clock.set(o.Start)
	}
	s.ctx, s.cancel = context.WithCancel(context.Background())
	if err := s.open(r); err != nil {
		s.cancel()
		s.close()
		return nil, err
	}
	s.publish()
	go s.run()
	return s, nil
}

// check は、ファイルや通信に触れずに分かる問題を調べる。
func (s *Server) check(r *auxdata.Report) error {
	c := s.cfg
	if c.AR.Session {
		r.Errorf("pos2-arsession=on cannot be used in real time")
	}
	if err := c.Check(config.Rtkrcv); err != nil {
		for line := range strings.Lines(err.Error()) {
			r.Errorf("%s", strings.TrimSpace(line))
		}
	}
	if _, err := engine.NewSession(c, new(engine.Reference)); err != nil {
		r.Errorf("%v", err)
	}
	if c.Server.Input[rover].Type == config.StreamOff {
		r.Errorf("no rover input: inpstr1-type=off")
	}
	for i, in := range c.Server.Input {
		if in.Type == config.StreamOff {
			continue
		}
		switch in.Format {
		case config.InputRTCM3, config.InputBINEX:
		case config.InputL6, config.InputSP3:
			if i == rover {
				r.Errorf("inpstr1-format is a format without observations")
			}
		case config.InputStat:
			r.Errorf("local corrections (inpstr%d-format=stat) are not supported yet", i+1)
		}
		if s.opt.Virtual && in.Type != config.StreamFile {
			r.Errorf("-virtual accepts file inputs only: inpstr%d-type", i+1)
		}
	}
	if c.Mode.Relative() && c.Server.Input[base].Type == config.StreamOff {
		r.Errorf("relative positioning needs a base station input: inpstr2-type=off")
	}
	if c.Direction != config.Forward {
		r.Warnf("pos1-soltype is ignored; real-time processing is always forward")
	}
	for i, a := range c.Antenna {
		used := i == 0 && c.Mode == config.FixedPos || i == 1 && c.Mode.Relative() && c.Mode != config.MovingBase
		if used && a.PosType != config.PosLLH && a.PosType != config.PosXYZ && (i == 0 || a.PosType == config.PosFile || a.PosType == config.PosRINEX) {
			r.Errorf("this ant%d-postype cannot be used in real time; specify coordinates", i+1)
		} else if p, ok := a.Fixed(); used && ok && p.Norm() < 1e6 {
			r.Errorf("no coordinates in ant%d-pos1 to ant%d-pos3", i+1, i+1)
		}
		if a.Type == "*" && (i == 0 && c.Mode != config.Single || i == 1 && c.Mode.Relative()) {
			r.Errorf("ant%d-anttype=* cannot be used in real time; specify the antenna type", i+1)
		}
	}
	if s.opt.FilterLevel > 0 {
		if !c.Mode.PPP() {
			r.Errorf("-opkf can be used only in PPP modes")
		} else if c.Files.Filter == "" {
			r.Errorf("-opkf needs an output file in file-pppkf")
		}
	}
	for i, path := range c.Server.CmdFile {
		if path == "" || c.Server.Input[i].Type == config.StreamOff {
			continue
		}
		var err error
		if s.files[i], err = command.Read(path); err != nil {
			r.Errorf("cannot read receiver command file: %v", err)
		}
	}
	return r.Err()
}

func (s *Server) streamOptions() stream.Options {
	ms := func(v int) time.Duration { return time.Duration(v) * time.Millisecond }
	v := &s.cfg.Server
	return stream.Options{Clock: s.clock, Timeout: ms(v.Timeout), Reconnect: ms(v.Reconnect), Proxy: v.Proxy, SwapMargin: float64(v.SwapMargin)}
}

// open は、入力と補助のファイルを調べて読み、出力を開く。出力のファイルは、入力に問題が無いと
// 分かってから作る。
func (s *Server) open(r *auxdata.Report) error {
	c, opt := s.cfg, s.streamOptions()
	for i, in := range c.Server.Input {
		if in.Type == config.StreamOff {
			continue
		}
		var err error
		if s.streams[i], err = stream.Open(in.Type, in.Path, stream.Read, opt); err != nil {
			r.Errorf("input%d: %v", i+1, err)
		}
	}
	if s.startTime(r); r.Errors == 0 {
		auxdata.CheckConfigFiles(c, r, s.period)
	}
	if err := r.Err(); err != nil {
		return err
	}
	s.openInputs()

	loader := &auxdata.Loader{Config: c, Report: r, Period: s.period, Epoch: s.period.Start, Station: s.opt.Station}
	s.data = loader.Load()
	if p, ok := c.Antenna[0].Fixed(); ok {
		s.data.Ref.RoverPos = p
	}
	s.base, _ = c.Antenna[1].Fixed()
	s.data.Ref.Base.Pos = s.base
	s.loadBiases(r, s.period.Start)
	if err := r.Err(); err != nil {
		return err
	}
	if s.cfg.InitRst {
		s.keep.Base, s.keep.BaseCount = coord.ECEF{}, 0
	}
	s.single = spp.New(c, s.data.Ref.Tables.Tables)
	s.restartSession()
	s.keep.Nav.Restart()

	if err := s.openOutputs(r, opt); err != nil {
		return err
	}
	if cmd := c.Server.StartCmd; cmd != "" {
		s.shell(cmd)
	}
	for i, st := range s.streams {
		if st == nil || st.Kind() == config.StreamFile {
			continue
		}
		s.commands[i] = make(chan string, 16)
		s.wait.Go(func() { s.pump(i, st, s.files[i].Start) })
	}
	return nil
}

// startTime は、時刻タグのある入力ファイルどうしの記録の期間が重なることを確かめて、処理する期間と、
// 始まりの時刻を決める。通信で受けるときは、現在の時刻を期間とする。
func (s *Server) startTime(r *auxdata.Report) {
	type recorded struct {
		index int
		auxdata.Span
	}
	var list []recorded
	for i, st := range s.streams {
		if st == nil {
			continue
		}
		if a, b, ok := st.Recorded(); ok {
			list = append(list, recorded{i, auxdata.Span{Start: a, End: b}})
		}
	}
	if !s.opt.IgnoreSync {
		for i := 1; i < len(list); i++ {
			a, b := list[0], list[i]
			if b.Start.Sub(a.End) > 0 || a.Start.Sub(b.End) > 0 {
				r.Errorf("recording periods of the input files do not overlap\n       input%d %v\n       input%d %v", a.index+1, a.Span, b.index+1, b.Span)
			}
		}
		stream.Sync(s.streams[:])
	}
	now := s.clock.GPST()
	s.period = auxdata.Span{Start: now, End: now}
	if len(list) == 0 {
		return
	}
	s.tagged = true
	if t, ok := s.streams[list[0].index].StartTime(); ok {
		s.clock.set(t)
		s.period = auxdata.Span{Start: t, End: list[0].End}
	}
}

func (s *Server) openInputs() {
	for i, in := range s.cfg.Server.Input {
		if s.streams[i] == nil {
			continue
		}
		o := decode.Options{Time: s.opt.Start, Clock: s.clock}
		if o.Time.IsZero() {
			if t, ok := s.streams[i].StartTime(); ok {
				o.Time = t
			} else if s.opt.Virtual || in.Type == config.StreamFile {
				o.Time = s.clock.GPST()
			}
		}
		if in.Format == config.InputRTCM3 || in.Format == config.InputL6 {
			o.Codes = s.cfg.RTCMOpt
		}
		s.inputs = append(s.inputs, &input{index: i, format: in.Format, opt: o, dec: newDecoder(in.Format, o)})
	}
}

func (s *Server) openOutputs(r *auxdata.Report, opt stream.Options) error {
	c := s.cfg
	for i, l := range c.Server.Log {
		if l.Type == config.StreamOff || s.streams[i] == nil {
			continue
		}
		var err error
		if s.logs[i], err = stream.Open(l.Type, l.Path, stream.Write, opt); err != nil {
			r.Errorf("log%d: %v", i+1, err)
		}
	}
	for i, o := range c.Server.Output {
		var st *stream.Stream
		if o.Type != config.StreamOff {
			var err error
			if st, err = stream.Open(o.Type, o.Path, stream.Write, opt); err != nil {
				r.Errorf("output%d: %v", i+1, err)
				continue
			}
		}
		s.outputs[i] = newOutput(c, o.Format, s.data.Geoid, st)
		if st != nil {
			_ = st.Write(s.outputs[i].w.AppendHeader(nil)) // つながっていなければ送らない
		}
	}
	s.monitor = newOutput(config.Default(), config.FormatLLH, s.data.Geoid, s.opt.Monitor)
	if s.opt.StatLevel > 0 {
		s.stat = &statFile{path: s.opt.StatPath, level: s.opt.StatLevel, nfreq: 1}
		if c.Mode != config.Single && c.Iono != config.IonoFree {
			s.stat.nfreq = c.NumFreq
		}
		if err := s.stat.open(s.clock.GPST()); err != nil {
			r.Errorf("cannot create statistics file: %v", err)
		}
	}
	if s.opt.FilterLevel > 0 {
		f, err := os.Create(c.Files.Filter)
		if err != nil {
			r.Errorf("cannot create PPP state file: %v", err)
			return r.Err()
		}
		s.kfFile, s.kf = f, bufio.NewWriter(f)
		if _, err := s.kf.Write(s.recorder.AppendHeader(nil)); err != nil {
			r.Errorf("%v", err)
		}
	}
	return r.Err()
}

// shell は、設定の命令を実行する。
func (s *Server) shell(cmd string) {
	c := exec.Command("/bin/sh", "-c", cmd)
	c.Stdout, c.Stderr = s.opt.Message, s.opt.Message
	if err := c.Run(); err != nil {
		fmt.Fprintf(s.opt.Message, "warning: cannot execute command: %s: %v\n", cmd, err)
	}
}

// loadBiases は、時刻 t の名前のバイアスのファイルを読む。読んであるものと同じなら何もしない。
func (s *Server) loadBiases(r *auxdata.Report, t gtime.Time) {
	f := s.cfg.Files
	name := strings.Join([]string{paths.Replace(f.DCB, t), paths.Replace(f.BIA, t), paths.Replace(f.FCB, t)}, "\x00")
	if name == s.biasPaths {
		return
	}
	s.biasPaths = name
	l := &auxdata.Loader{Config: s.cfg, Report: r, Period: auxdata.Span{Start: t, End: t}, Station: s.opt.Station}
	b := new(navstore.Biases)
	before := r.Errors
	if ok := l.Biases(b); ok && r.Errors == before {
		s.keep.Nav.PutBiases(b)
	}
}

// restartSession は、測位計算を始めからやり直す。
func (s *Server) restartSession() {
	ses, err := engine.NewSession(s.cfg, &s.data.Ref)
	if err != nil { // 同じ設定で確かめてある
		panic(err)
	}
	s.session, s.last = ses, nil
	ses.SetBase(s.base)
	if s.opt.FilterLevel > 0 {
		s.recorder = ses.PPP().Recorder(s.opt.FilterLevel)
	}
}

func (s *Server) setBase(p coord.ECEF) {
	s.base = p
	s.session.SetBase(p)
}

func (s *Server) logf(l Level, format string, a ...any) {
	if s.log != nil {
		s.log.Printf(l, s.clock.GPST().Format(1), format, a...)
	}
}

func (s *Server) sleep(d time.Duration) bool {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-t.C:
		return true
	case <-s.ctx.Done():
		return false
	}
}

// run は、データが届くたびに処理する。
func (s *Server) run() {
	defer close(s.done)
	var src source
	if s.opt.Virtual {
		src = newVirtualSource(s.streams[:])
	} else {
		live := newLiveSource(s.ctx, s.streams[:], func(i int, err error) {
			if errors.Is(err, io.EOF) {
				s.logf(Warning, "input%d reached end of file", i+1)
			} else {
				s.logf(Error, "cannot read input%d: %v", i+1, err)
			}
		})
		defer live.wait.Wait()
		defer live.ticker.Stop()
		src = live
	}
	byIndex := map[int]*input{}
	for _, in := range s.inputs {
		byIndex[in.index] = in
	}
	tick := s.clock.Tick()
	s.nextNull, s.nextNMEA = tick+1000, tick
	for {
		p, err := src.next(s.ctx)
		if err != nil {
			if !errors.Is(err, io.EOF) && !errors.Is(err, context.Canceled) {
				s.err = err
				s.logf(Error, "cannot read input: %v", err)
			}
			break
		}
		if s.opt.Virtual {
			s.clock.advance(p.Tick)
		}
		if !p.Time.IsZero() {
			s.clock.set(p.Time)
		}
		if p.index >= 0 {
			if l := s.logs[p.index]; l != nil {
				_ = l.Write(p.Data) // 失敗は、ストリームの状態に残る
			}
			s.receive(byIndex[p.index], p.Data)
		}
		s.periodic()
	}
	s.publishAll = true
	s.publish()
	s.finish()
}

// periodic は、時間ごとに行う処理をする。
func (s *Server) periodic() {
	tick := s.clock.Tick()
	if tick >= s.nextNull { // 解が無い間も、1秒ごとに衛星の情報を出す
		s.nextNull = tick + 1000
		if s.last == nil || s.last.Solution.Status == solution.None {
			s.write(s.last)
		}
		if s.stat != nil {
			if err := s.stat.flush(); err != nil {
				s.logf(Error, "cannot write statistics file: %v", err)
			}
		}
	}
	for i := range s.files {
		if s.commands[i] == nil {
			continue
		}
		for j := range s.files[i].Periodic {
			if c := &s.files[i].Periodic[j]; tick >= c.Next {
				c.Next = tick + c.Period
				select {
				case s.commands[i] <- c.Text:
				default: // 送信が間に合っていない
				}
			}
		}
	}
	if s.cfg.Server.NMEAReq != config.NMEAOff && tick >= s.nextNMEA {
		s.nextNMEA = tick + int64(max(s.cfg.Server.NMEACycle, 1000))
		s.requestNMEA()
	}
	s.publish()
}

// requestNMEA は、基準局の入力に、ローバーの位置を GGA で知らせる。
func (s *Server) requestNMEA() {
	st := s.streams[base]
	if st == nil || st.Status().State < stream.Connected {
		return
	}
	sol := solution.Solution{Status: solution.Single, Time: s.clock.GPST()}
	if p := s.cfg.Server.NMEAPos; s.cfg.Server.NMEAReq == config.NMEALatLon {
		sol.Pos = coord.Geodetic{Lat: p[0] * coord.Deg, Lon: p[1] * coord.Deg, H: p[2]}.ECEF()
	} else if s.last != nil {
		sol.Pos = s.last.Solution.Pos
	}
	if sol.Pos.Norm() > 0 {
		_ = st.Write(s.monitor.w.AppendGGA(nil, &sol))
	}
}

// epoch は、ローバーの最後のエポックを測位して、結果を書く。
func (s *Server) epoch() {
	begin := time.Now()
	obs := s.obs[rover]
	t := obs[0].Time
	var before gtime.Time
	if s.last != nil {
		before = s.last.Solution.Time
	}
	if dt := t.Sub(before); dt < s.cfg.Interval/2 { // 同じか前の時刻の観測が、また届いた
		s.skipped++
		if dt > -1 {
			return
		}
		// 受信機が誤った先の時刻を一度出しても、止まったままにならないようにする。
		if s.behind++; s.behind < maxBehind {
			return
		}
		s.logf(Warning, "observation time went back from %v to %v; restarting positioning", before, t)
		s.restartSession()
		before = gtime.Time{}
	}
	s.behind = 0
	r := &auxdata.Report{W: logWriter{s}}
	s.loadBiases(r, t)
	s.epochs++
	res := s.session.Process(engine.Epoch{Rover: obs, Base: s.obs[base]}, s.keep.Nav)
	if !s.cfg.Mode.Relative() {
		res.Base = coord.ECEF{}
	}
	s.last, s.dirty = res, true
	if !before.IsZero() {
		s.interval = res.Solution.Time.Sub(before)
	}
	s.explain(res)
	if s.kf != nil {
		s.buf = s.recorder.AppendEpoch(s.buf[:0], t)
		if _, err := s.kf.Write(s.buf); err != nil {
			s.logf(Error, "cannot write PPP state file: %v", err)
		}
	}
	if res.Solution.Status != solution.None {
		if !s.tagged {
			s.clock.set(res.Solution.Time.Add(time.Since(begin).Seconds()))
		}
		if s.stat != nil {
			if err := s.stat.write(res); err != nil {
				s.logf(Error, "cannot write statistics file: %v", err)
			}
		}
		s.write(res)
	}
	s.cost = time.Since(begin)
}

// explain は、解が無くなったときと戻ったときに知らせる。
func (s *Server) explain(r *engine.Result) {
	reason := ""
	if r.Solution.Status == solution.None && r.Reason != nil {
		reason = r.Reason.Error()
	}
	if reason == s.reason {
		return
	}
	if s.reason = reason; reason == "" {
		s.logf(Warning, "solutions available again from %v", r.Solution.Time)
	} else {
		s.logf(Warning, "no solution at %v: %s", r.Solution.Time, reason)
	}
}

// write は、結果をすべての出力に書く。
func (s *Server) write(r *engine.Result) {
	if r == nil {
		return
	}
	for i := range s.outputs {
		if o := &s.outputs[i]; o.st != nil {
			s.buf = o.append(s.buf[:0], r)
			_ = o.st.Write(s.buf) // 失敗は、ストリームの状態に残る
		}
	}
	if s.monitor.st != nil {
		s.buf = s.monitor.w.AppendSolution(s.buf[:0], &r.Solution, r.Base)
		_ = s.monitor.st.Write(s.buf)
	}
	s.solutions.Lock()
	defer s.solutions.Unlock()
	if len(s.solutions.list) < maxSolutions {
		s.solutions.list = append(s.solutions.list, Located{r.Solution, r.Base})
	}
}

// logWriter は、補助のファイルを読み直したときの問題を、知らせに加える。
type logWriter struct{ s *Server }

func (w logWriter) Write(b []byte) (int, error) {
	w.s.logf(Warning, "%s", strings.TrimSpace(string(b)))
	return len(b), nil
}

// finish は、出力を書き終えて閉じる。
func (s *Server) finish() {
	if s.kf != nil {
		if _, err := s.kf.Write(s.recorder.AppendTrailer(nil)); err != nil && s.err == nil {
			s.err = err
		}
	}
	s.cancel()
	s.close()
	s.wait.Wait()
}

func (s *Server) close() {
	for i := range s.streams {
		for _, st := range []*stream.Stream{s.streams[i], s.logs[i]} {
			if st != nil {
				st.Close()
			}
		}
	}
	keep := func(err error) {
		if s.err == nil {
			s.err = err
		}
	}
	for i := range s.outputs {
		if st := s.outputs[i].st; st != nil {
			keep(st.Close())
		}
	}
	if s.stat != nil {
		keep(s.stat.close())
	}
	if s.kf != nil {
		keep(s.kf.Flush())
		keep(s.kfFile.Close())
	}
	if s.data != nil {
		s.data.Close()
	}
}

// Done は、測位が終わると閉じる。
func (s *Server) Done() <-chan struct{} { return s.done }

// Stop は、受信機に終わりの命令を送ってから、測位を止める。
func (s *Server) Stop() error {
	s.stop.Do(func() {
		ctx, cancel := context.WithTimeout(s.ctx, stopTimeout)
		var wait sync.WaitGroup
		for i, st := range s.streams {
			if c := s.files[i].Stop; st != nil && c != "" && st.Status().State >= stream.Connected {
				wait.Go(func() {
					if err := st.SendCommand(ctx, c); err != nil && s.ctx.Err() == nil {
						fmt.Fprintf(s.opt.Message, "warning: cannot send stop commands to input%d: %v\n", i+1, err)
					}
					s.sleep(200 * time.Millisecond) // 送り終わるまで、接続を閉じない
				})
			}
		}
		wait.Wait()
		cancel()
		s.cancel()
		<-s.done
		if cmd := s.cfg.Server.StopCmd; cmd != "" {
			s.shell(cmd)
		}
	})
	return s.err
}

// Exists は、出力するファイルのうち、すでにあるものを返す。上書きしてよいかを尋ねるために使う。
func Exists(c *config.Config, now gtime.Time) (list []string) {
	add := func(kind config.StreamType, path string) {
		if kind != config.StreamFile {
			return
		}
		name, _, _ := strings.Cut(path, "::")
		name = paths.Replace(name, now)
		if st, err := os.Stat(filepath.Clean(name)); name != "" && err == nil && !st.IsDir() {
			list = append(list, name)
		}
	}
	for _, o := range c.Server.Output {
		add(o.Type, o.Path)
	}
	for _, l := range c.Server.Log {
		add(l.Type, l.Path)
	}
	return list
}
