package rtserver

import (
	"bufio"
	"os"
	"path/filepath"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// output は、解の1つの書き先。
type output struct {
	st   *stream.Stream // nil なら書かない
	w    *solution.Writer
	stat bool // 統計を書く
}

func newOutput(c *config.Config, format config.SolFormat, geoid coord.Geoid, st *stream.Stream) output {
	opt := c.Output
	opt.Format = format
	return output{st: st, w: solution.NewWriter(opt, geoid), stat: format == config.FormatStat}
}

// append は、結果 r を書く文字列を b に加える。
func (o *output) append(b []byte, r *engine.Result) []byte {
	if o.stat {
		if r.Stat != nil {
			b = solution.AppendStat(b, r.Stat)
		}
		return b
	}
	return o.w.AppendSatellites(o.w.AppendSolution(b, &r.Solution, r.Base), &r.Solution, r.Sats)
}

// statFile は、統計のファイル。1日ごとに、日付の記号を使った次の名前のファイルに切り替える。
type statFile struct {
	path  string // 置き換える前の名前
	level config.StatLevel
	nfreq int
	day   int64
	f     *os.File
	w     *bufio.Writer
	buf   []byte
}

// open は、時刻 t の名前のファイルを開く。同じ名前のファイルがあれば、後ろに書き足す。
func (s *statFile) open(t gtime.Time) error {
	if err := s.close(); err != nil {
		return err
	}
	name := paths.Replace(s.path, t)
	if err := os.MkdirAll(filepath.Dir(name), 0o777); err != nil {
		return err
	}
	f, err := os.OpenFile(name, os.O_CREATE|os.O_APPEND|os.O_WRONLY, 0o666)
	if err != nil {
		return err
	}
	s.f, s.w, s.day = f, bufio.NewWriter(f), t.Sec/86400
	return nil
}

func (s *statFile) write(r *engine.Result) error {
	if r.Stat == nil {
		return nil
	}
	if s.f == nil || r.Solution.Time.Sec/86400 != s.day {
		if err := s.open(r.Solution.Time); err != nil {
			return err
		}
	}
	s.buf = solution.AppendStat(s.buf[:0], r.Stat)
	if s.level >= config.StatResidual {
		s.buf = solution.AppendResiduals(s.buf, r.Solution.Time, r.Sats, s.nfreq)
	}
	_, err := s.w.Write(s.buf)
	return err
}

func (s *statFile) flush() error {
	if s.f == nil {
		return nil
	}
	return s.w.Flush()
}

func (s *statFile) close() error {
	if s.f == nil {
		return nil
	}
	err := s.w.Flush()
	if e := s.f.Close(); err == nil {
		err = e
	}
	s.f = nil
	return err
}
