// Package postproc は、ファイルの観測を時刻順に処理して、解をファイルに書く。
package postproc

import (
	"bufio"
	"errors"
	"fmt"
	"io"
	"os"
	"path/filepath"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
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

// Run は処理を行う。入力に問題があれば、内容を Stderr に表示して auxdata.ErrInput を返し、解の
// ファイルは作らない。
func (j *Job) Run() error {
	r := &auxdata.Report{W: j.Stderr}
	if len(j.Inputs) == 0 {
		r.Errorf("no input files")
		return auxdata.ErrInput
	}
	if !j.Start.IsZero() && !j.End.IsZero() && j.End.Sub(j.Start) < 0 {
		r.Errorf("the processing period ends before it starts: %v", auxdata.Span{Start: j.Start, End: j.End})
		return auxdata.ErrInput
	}
	if err := j.Config.Check(config.Rnx2rtkp); err != nil {
		return err
	}
	if _, err := engine.NewSession(j.Config, new(engine.Reference)); err != nil {
		return err
	}
	if j.FilterLevel > 0 {
		if !j.Config.Mode.PPP() {
			return errors.New("-opkf can be used only in PPP modes")
		}
		if j.Config.Files.Filter == "" {
			return errors.New("-opkf needs an output file in file-pppkf")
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
func (j *Job) open(d *data, r *auxdata.Report) (*output, error) {
	o := &output{w: solution.NewWriter(j.Config.Output, d.Geoid), sol: bufio.NewWriter(j.Stdout)}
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
			r.Warnf("no statistics file is written when solutions go to standard output")
		}
	} else {
		start := j.Start
		if start.IsZero() {
			start = d.obs[0].Time
		}
		path := paths.Replace(j.Output, start)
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
	_, err := o.sol.Write(j.header(d, o.w))
	return o, err
}

// header は、解のファイルの見出しを作る。
func (j *Job) header(d *data, w *solution.Writer) []byte {
	var b []byte
	obs := d.obs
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
			b = fmt.Appendf(b, "%% inp file   : %s\n", paths.Replace(f, j.Start))
		}
		var s auxdata.Span
		for i := range obs {
			if obs[i].Rcv == gnss.Rover {
				if s.End = obs[i].Time; s.Start.IsZero() {
					s.Start = s.End
				}
			}
		}
		for _, x := range []struct {
			name string
			t    gtime.Time
		}{{"start", s.Start}, {"end  ", s.End}} {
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
	if c.Mode.Relative() && c.Mode != config.MovingBase {
		b = append(w.AppendBase(append(b, "% ref pos    :"...), d.Ref.Base.Pos), '\n')
	}
	if c.Output.Header || c.Output.OptionHeader {
		b = append(b, "%\n"...)
	}
	return b
}

// writeStat は、1エポックの統計を書く。
func (o *output) writeStat(c *config.Config, r *engine.Result) error {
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
