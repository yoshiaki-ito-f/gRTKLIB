// Package postproc は、ファイルの観測を時刻順に処理して、解をファイルに書く。
package postproc

import (
	"bufio"
	"errors"
	"fmt"
	"io"
	"os"
	"path/filepath"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/ppp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// Job は、後処理の1回の実行。
type Job struct {
	Program       string // 解の見出しに書くプログラム名と版
	Config        *config.Config
	Start, End    gtime.Time // 処理期間(GPS時刻)。ゼロ値なら観測の範囲
	Inputs        []string
	SubstituteSSR string // 代替の補正のファイル。無ければ空
	Station       string // 観測点の名前。空なら、観測ファイルの見出しの名前
	FilterLevel   int    // PPP の状態の記録(file-pppkf)の詳しさ。0 なら書かない
	Output        string // 解のファイル。空なら Stdout に書く
	Stdout        io.Writer
	Stderr        io.Writer
}

// Run は処理を行う。入力に問題があれば、内容を Stderr に表示して ErrInput を返し、解の
// ファイルは作らない。
func (j *Job) Run() error {
	r := &report{w: j.Stderr}
	if len(j.Inputs) == 0 {
		r.errorf("入力ファイルがありません")
		return ErrInput
	}
	if !j.Start.IsZero() && !j.End.IsZero() && j.End.Sub(j.Start) < 0 {
		r.errorf("処理期間の終わりが始まりより前です: %v", span{j.Start, j.End})
		return ErrInput
	}
	if err := j.Config.Check(config.Rnx2rtkp); err != nil {
		return err
	}
	if _, err := engine.NewSession(j.Config, new(engine.Reference)); err != nil {
		return err
	}
	if j.Config.Mode.PPP() && j.Config.Direction != config.Forward {
		return errors.New("PPP では、前向きの処理(pos1-soltype=forward)だけを使えます")
	}
	if j.FilterLevel > 0 {
		if !j.Config.Mode.PPP() {
			return errors.New("-opkf は、PPP のモードでだけ使えます")
		}
		if j.Config.Files.Filter == "" {
			return errors.New("-opkf を使うときは、設定の file-pppkf に出力先のファイルを指定してください")
		}
	}
	inputs, err := j.checkInputs(r)
	if err != nil {
		return err
	}
	d, err := j.load(inputs, r)
	if err != nil {
		return err
	}
	defer d.close()

	out, err := j.open(d, r)
	if err != nil {
		return err
	}
	err = j.process(d, out)
	if e := out.close(); err == nil {
		err = e
	}
	return err
}

// output は、解と統計の書き先。
type output struct {
	w     *solution.Writer
	sol   *bufio.Writer
	stat  *bufio.Writer // 書かないなら nil
	kf    *bufio.Writer // PPP の状態。書かないなら nil
	nfreq int           // 残差を書く周波数の数
	files []*os.File
	buf   []byte
}

func (o *output) close() error {
	err := o.sol.Flush()
	for _, w := range []*bufio.Writer{o.stat, o.kf} {
		if w == nil {
			continue
		}
		if e := w.Flush(); err == nil {
			err = e
		}
	}
	for _, f := range o.files {
		if e := f.Close(); err == nil {
			err = e
		}
	}
	return err
}

// open は、解と統計のファイルを作り、見出しを書く。
func (j *Job) open(d *data, r *report) (*output, error) {
	o := &output{w: solution.NewWriter(j.Config.Output, d.geoid), sol: bufio.NewWriter(j.Stdout)}
	level := j.Config.Output.Stat
	create := func(path string) (*bufio.Writer, error) {
		f, err := os.Create(path)
		if err != nil {
			return nil, err
		}
		o.files = append(o.files, f)
		return bufio.NewWriterSize(f, 1<<16), nil
	}
	if j.FilterLevel > 0 {
		var err error
		if o.kf, err = create(j.Config.Files.Filter); err != nil {
			return nil, err
		}
	}
	if j.Output == "" {
		if level != config.StatOff {
			r.warnf("解を標準出力に書くときは、統計のファイルを作りません")
		}
	} else {
		start := j.Start
		if start.IsZero() {
			start = d.obs[0].Time
		}
		path := replaceTime(j.Output, start)
		if err := os.MkdirAll(filepath.Dir(path), 0o777); err != nil {
			return nil, err
		}
		var err error
		if o.sol, err = create(path); err != nil {
			return nil, err
		}
		if level != config.StatOff {
			if o.stat, err = create(path + ".stat"); err != nil {
				return nil, err
			}
		}
	}
	_, err := o.sol.Write(j.header(d.obs))
	return o, err
}

// header は、解のファイルの見出しを作る。
func (j *Job) header(obs []gnss.Observation) []byte {
	var b []byte
	c := j.Config
	if c.Output.Format == config.FormatNMEA {
		return nil
	}
	if c.Output.Header {
		b = fmt.Appendf(b, "%% program    : %s\n", j.Program)
		files := append([]string(nil), j.Inputs...)
		for _, f := range []string{c.Files.BIA, c.Files.FCB, c.Files.DCB} {
			if f != "" {
				files = append(files, f)
			}
		}
		for _, f := range files {
			b = fmt.Appendf(b, "%% inp file   : %s\n", replaceTime(f, j.Start))
		}
		var s span
		for i := range obs {
			if obs[i].Rcv == gnss.Rover {
				if s.end = obs[i].Time; s.start.IsZero() {
					s.start = s.end
				}
			}
		}
		for _, x := range []struct {
			name string
			t    gtime.Time
		}{{"start", s.start}, {"end  ", s.end}} {
			week, tow := x.t.GPS()
			t, sys := x.t, "GPST"
			switch c.Output.TimeSys {
			case config.UTC:
				t, sys = gtime.GPSToUTC(t), "UTC"
			case config.JST:
				t, sys = gtime.GPSToUTC(t).Add(9*3600), "JST"
			}
			b = fmt.Appendf(b, "%% obs %s  : %s %s (week%04d %8.1fs)\n", x.name, t.Format(1), sys, week, tow)
		}
	}
	if c.Output.OptionHeader {
		b = solution.AppendOptions(b, c)
	}
	if c.Output.Header || c.Output.OptionHeader {
		b = append(b, "%\n"...)
	}
	return b
}

// epochTolerance は、同じエポックとみなす時刻の差(s)。
const epochTolerance = 0.005

// process は、エポックごとに測位して解を書く。
func (j *Job) process(d *data, out *output) error {
	s, err := engine.NewSession(j.Config, d.ref)
	if err != nil {
		return err
	}
	if _, err := out.sol.Write(out.w.AppendHeader(nil)); err != nil {
		return err
	}
	var rec *ppp.Recorder
	out.nfreq = 1
	if j.Config.Mode.PPP() && j.Config.Iono != config.IonoFree {
		out.nfreq = j.Config.NumFreq
	}
	if out.kf != nil {
		rec = s.PPP().Recorder(j.FilterLevel)
		if _, err := out.kf.Write(rec.AppendHeader(nil)); err != nil {
			return err
		}
	}
	var last *lastSolution
	if j.Config.Output.StaticSingle && j.Config.Mode == config.PPPStatic {
		last = new(lastSolution)
	}
	use := func(o *gnss.Observation) bool {
		return o.Rcv == gnss.Rover && j.Config.Systems.Has(o.Sat.System()) && j.Config.ExclSats[o.Sat] != gnss.Exclude
	}
	var epoch []gnss.Observation
	for i := 0; i < len(d.obs); {
		if d.obs[i].Rcv != gnss.Rover {
			i++
			continue
		}
		t := d.obs[i].Time
		epoch = epoch[:0]
		for ; i < len(d.obs) && d.obs[i].Rcv == gnss.Rover && d.obs[i].Time.Sub(t) <= epochTolerance; i++ {
			if use(&d.obs[i]) {
				epoch = append(epoch, d.obs[i])
			}
		}
		for _, c := range d.corrections {
			if err := c.advance(t, d.nav); err != nil {
				return err
			}
		}
		if len(epoch) == 0 {
			continue
		}
		res := s.Process(engine.Epoch{Rover: epoch}, d.nav)
		if last != nil {
			last.add(&res.Solution)
		}
		if err := out.write(j.Config, res, last == nil); err != nil {
			return err
		}
		if rec != nil {
			out.buf = rec.AppendEpoch(out.buf[:0], t)
			if _, err := out.kf.Write(out.buf); err != nil {
				return err
			}
		}
	}
	if last != nil && last.sol.Status != solution.None {
		if _, err := out.sol.Write(out.w.AppendSolution(nil, &last.sol, coord.ECEF{})); err != nil {
			return err
		}
	}
	if rec != nil {
		if _, err := out.kf.Write(rec.AppendTrailer(nil)); err != nil {
			return err
		}
	}
	return nil
}

// lastSolution は、スタティックで1つだけ書く解(out-solstatic=single)。
type lastSolution struct {
	sol  solution.Solution
	time gtime.Time // 最初の解の時刻
}

// add は、解の種類がこれまでより悪くなければ、s を採用する。
func (l *lastSolution) add(s *solution.Solution) {
	rank := [...]int{solution.None: 6, solution.Fix: 1, solution.Float: 2, solution.SBAS: 3, solution.DGPS: 4,
		solution.Single: 5, solution.PPP: 1, solution.DeadReckoning: 6}
	if s.Status == solution.None {
		return
	}
	if l.time.IsZero() {
		l.time = s.Time
	}
	if rank[s.Status] <= rank[l.sol.Status] {
		l.sol = *s
		l.sol.Time = l.time
	}
}

// write は、1エポックの統計と、sol が真なら解を書く。
func (o *output) write(c *config.Config, r *engine.Result, sol bool) error {
	if r.Solution.Status == solution.None {
		return nil
	}
	if sol {
		o.buf = o.w.AppendSolution(o.buf[:0], &r.Solution, r.Base)
		if _, err := o.sol.Write(o.buf); err != nil {
			return err
		}
	}
	if o.stat == nil || r.Stat == nil {
		return nil
	}
	o.buf = solution.AppendStat(o.buf[:0], r.Stat)
	if c.Output.Stat >= config.StatResidual {
		o.buf = solution.AppendResiduals(o.buf, r.Solution.Time, r.Sats, o.nfreq)
	}
	_, err := o.stat.Write(o.buf)
	return err
}
