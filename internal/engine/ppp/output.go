package ppp

import (
	"fmt"
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const nsPerMeter = 1e9 / coord.C

func std(s *kf.State, k kf.Key) float64 { return math.Sqrt(max(s.Var(k), 0)) }

// Satellites は、このエポックで観測した衛星の状態を dst に加える。
func (s *Solver) Satellites(dst []solution.SatStatus) []solution.SatStatus {
	for i := range s.obs {
		o := &s.obs[i]
		g := make([]solution.SignalStatus, s.nsig)
		for f := range g {
			g[f] = o.track.signal[f].SignalStatus
		}
		dst = append(dst, solution.SatStatus{Sat: o.Sat, Used: o.track.used, AzEl: o.track.azel, Signals: g})
	}
	return dst
}

// Stat は、このエポックの推定値を返す。
func (s *Solver) Stat(sol *solution.Solution) *solution.Stat {
	x := s.state
	if sol.Status == solution.Fix {
		x = s.fixed
	}
	estimate := func(k kf.Key, scale float64) solution.Estimate {
		return solution.Estimate{X: x.X(k) * scale, Y: std(x, k) * scale}
	}
	p := &solution.PPPStat{SSR: s.substitute != config.SubOff, Substitute: int(s.substitute)}
	st := &solution.Stat{Time: sol.Time, Status: sol.Status, PPP: p}
	for i := range st.Pos {
		st.Pos[i] = solution.Estimate{X: sol.Pos[i], Y: std(x, keyPos+kf.Key(i))}
	}
	if s.cfg.Dynamics == config.Accel {
		pos := sol.Pos.Geodetic()
		st.Motion = &solution.Motion{Vel: pos.ToENU(vector(s.state, keyPos+3)), Acc: pos.ToENU(vector(s.state, keyPos+6))}
	}
	for i := range 2 {
		e := estimate(keyClock+kf.Key(i), nsPerMeter)
		st.Clock[i], st.Clock[2+i] = e.X, e.Y
	}
	gps := x.X(keyClock)
	for i, sys := range [...]gnss.System{gnss.GLONASS, gnss.Galileo, gnss.QZSS, gnss.BeiDou} {
		if s.cfg.Systems.Has(sys) {
			k := keyClock + kf.Key(sys.ClockIndex())
			p.ISB[i] = solution.Estimate{X: (x.X(k) - gps) * nsPerMeter, Y: std(x, k) * nsPerMeter}
		}
	}
	if s.beidou2Bias() {
		for i := range 3 {
			e := estimate(keyBeiDou2+kf.Key(i), nsPerMeter)
			p.ISB[5+i] = solution.Estimate{X: p.ISB[3].X + e.X, Y: e.Y}
		}
	}
	if s.cfg.Trop.Estimated() {
		st.Trop = []solution.Estimate{estimate(keyTrop, 1)}
		if s.cfg.Trop == config.TropZTDGrad {
			p.Gradient = &[2]solution.Estimate{estimate(keyTrop+1, 1), estimate(keyTrop+2, 1)}
		}
	}
	var dirs []coord.AzEl
	for i := range s.obs {
		if t := s.obs[i].track; t.signal[0].Valid {
			dirs = append(dirs, t.azel)
		}
	}
	p.DOP, p.NumDOP = coord.ComputeDOP(dirs, s.cfg.ElMask), len(dirs)
	if s.cfg.Iono == config.IonoEstimate {
		for i := range s.obs {
			o := &s.obs[i]
			if k := keyIonosphere(o.Sat); o.track.used && s.state.X(k) != 0 {
				st.Iono = append(st.Iono, solution.IonoStat{Sat: o.Sat, AzEl: o.track.azel, Delay: estimate(k, 1)})
			}
		}
	}
	return st
}

// column は、状態の記録の1列。
type column struct {
	key        kf.Key
	name       string // 値の見出し
	cov        string // 分散の見出し
	width, dig int
	scale      float64
}

// columns は、状態の記録の列を並べる。使っていない状態も含む。
func (s *Solver) columns() (list []column) {
	add := func(k kf.Key, width, dig int, scale float64, name, cov string) {
		list = append(list, column{key: k, name: name, cov: fmt.Sprintf("%14s", cov), width: width, dig: dig, scale: scale})
	}
	axes := func(k kf.Key, width int, name string) {
		for i, a := range [...]string{"X", "Y", "Z"} {
			add(k+kf.Key(i), width, 3, 1, fmt.Sprintf("%*s", width, name+"-"+a), "c"+name+"-"+a)
		}
	}
	axes(keyPos, 15, "POS")
	if s.cfg.Dynamics == config.Accel {
		axes(keyPos+3, 10, "VEL")
		axes(keyPos+6, 7, "ACC")
	}
	for i, n := range [...]string{"GPS", "GLO", "GAL", "QZS", "BDS", "IRN", "BDS2"} {
		add(keyClock+kf.Key(i), 7, 3, nsPerMeter, fmt.Sprintf("%7s", "CLK"+n), "cCLK"+n)
	}
	if s.cfg.Trop.Estimated() {
		add(keyTrop, 6, 3, 1, "   TRP", "cTRP")
		if s.cfg.Trop == config.TropZTDGrad {
			add(keyTrop+1, 6, 3, 1, "GRAD-N", "cGRAD-N")
			add(keyTrop+2, 6, 3, 1, "GRAD-E", "cGRAD-E")
		}
	}
	if s.cfg.Iono == config.IonoEstimate {
		for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
			add(keyIonosphere(i), 7, 3, 1, "ION-"+i.String(), "      cION-"+i.String())
		}
	}
	numbered := func(k kf.Key, n int, scale float64, name string) {
		for i := range n {
			add(k+kf.Key(i), 7, 3, scale, fmt.Sprintf(" %s-%d", name, i+1), fmt.Sprintf("       c%s-%d", name, i+1))
		}
	}
	if s.cfg.Systems.Has(gnss.BeiDou) {
		numbered(keyBeiDou2, 3, nsPerMeter, "BDSB")
	}
	if s.nsig >= 3 {
		numbered(keyBand3, gnss.NumClocks, 1, "IFB3")
	}
	if s.nsig >= 4 {
		numbered(keyBand4, gnss.NumClocks, 1, "IFB4")
	}
	for f := range s.nsig {
		for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
			add(keyBias(i, f), 10, 3, 1, fmt.Sprintf("  AMB%d-%s", f+1, i), fmt.Sprintf("     cAMB%d-%s", f+1, i))
		}
	}
	return list
}

// Recorder は、状態の値と分散をエポックごとに記録する(-opkf)。
type Recorder struct {
	s       *Solver
	level   int // 1:値、2:値と分散、3:さらに最後の共分散行列
	columns []column
}

// Recorder は、詳しさ level の記録を始める。
func (s *Solver) Recorder(level int) *Recorder {
	return &Recorder{s: s, level: level, columns: s.columns()}
}

// AppendHeader は見出しを書く。
func (r *Recorder) AppendHeader(b []byte) []byte {
	title := "#(states)"
	if r.level > 1 {
		title = "#(states+dcov)"
	}
	b = fmt.Appendf(b, "%-15s%8s,Q", title, "GPST")
	for i := range r.columns {
		b = append(append(b, ','), r.columns[i].name...)
	}
	if r.level > 1 {
		b = r.appendNames(b)
	}
	return append(b, '\n')
}

func (r *Recorder) appendNames(b []byte) []byte {
	for i := range r.columns {
		b = append(append(b, ','), r.columns[i].cov...)
	}
	return b
}

// AppendEpoch は、直前に処理した、時刻 t の観測による状態を書く。解けなければ何も書かない。
func (r *Recorder) AppendEpoch(b []byte, t gtime.Time) []byte {
	if r.s.stored == solution.None {
		return b
	}
	b = t.Append(b, 3)
	b = fmt.Appendf(b, ",%d", r.s.stored)
	x := r.s.state
	for i := range r.columns {
		c := &r.columns[i]
		b = fmt.Appendf(b, ",%*.*f", c.width, c.dig, x.X(c.key)*c.scale)
	}
	if r.level > 1 {
		for i := range r.columns {
			b = fmt.Appendf(b, ",%14.6e", x.Var(r.columns[i].key))
		}
	}
	return append(b, '\n')
}

// AppendTrailer は、最後の共分散行列を書く。
func (r *Recorder) AppendTrailer(b []byte) []byte {
	if r.level < 3 {
		return b
	}
	names := r.appendNames(nil)
	b = append(append(b, "#(ccov)"...), names[1+len("#(ccov)"):]...) // 行の種類を、最初の見出しの空白に重ねる
	b = append(b, '\n')
	for i := range r.columns {
		for j := range r.columns {
			b = fmt.Appendf(b, "%14.6e,", r.s.state.Cov(r.columns[j].key, r.columns[i].key))
		}
		b = append(b, '\n')
	}
	return b
}
