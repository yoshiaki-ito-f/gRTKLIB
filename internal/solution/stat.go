package solution

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Estimate は推定値と、その標準偏差または固定解。
type Estimate struct{ X, Y float64 }

// Motion は速度(m/s)と加速度(m/s²)。
type Motion struct{ Vel, Acc coord.ENU }

// Stat は、統計ファイルに書く1エポックの推定値。測位エンジンが作る。
//
// 各 Estimate の Y は、PPP では標準偏差、RTK では固定解の値になる。
type Stat struct {
	Time   gtime.Time
	Status Status
	Pos    [3]Estimate // ECEF の x、y、z(m)

	Motion      *Motion // nil なら $VELACC を書かない
	MotionFixed Motion

	Clock [4]float64 // $CLK の4つの値(ns)
	Trop  []Estimate // $TROP(m)。PPP は1個、RTK は移動局と基準局の2個
	Iono  []IonoStat // $ION
	PPP   *PPPStat   // PPP だけの項目
}

// IonoStat は1衛星の電離層遅延。
type IonoStat struct {
	Sat   gnss.Sat
	AzEl  coord.AzEl
	Delay Estimate // m
}

// PPPStat は PPP だけで書く項目。
type PPPStat struct {
	ISB        [8]Estimate // 系間の時計差(ns)。GLONASS、Galileo、QZSS、BeiDou、BeiDou-2、BeiDou-2 の種類別3つ
	Gradient   *[2]Estimate
	DOP        coord.DOP
	NumDOP     int
	SSR        bool // 代替の補正を使っている
	Substitute int
}

// record は「$名前,週,秒,状態」までを書く。
func (l *line) record(name string, s *Stat, week int, tow float64) *line {
	return l.str(name).sd(week, 0).sf(tow, 0, 3).sd(int(s.Status), 0)
}

// AppendStat は推定値の記録(out-outstat=state)を書く。
func AppendStat(b []byte, s *Stat) []byte {
	if s.Status == None {
		return b
	}
	l := line{b, ","}
	week, tow := s.Time.GPS()
	rec := func(name string) *line { return l.record(name, s, week, tow) }

	rec("$POS").sf(s.Pos[0].X, 0, 4).sf(s.Pos[1].X, 0, 4).sf(s.Pos[2].X, 0, 4)
	l.sf(s.Pos[0].Y, 0, 4).sf(s.Pos[1].Y, 0, 4).sf(s.Pos[2].Y, 0, 4).str("\n")
	if s.Motion != nil {
		rec("$VELACC")
		for _, m := range [2]*Motion{s.Motion, &s.MotionFixed} {
			l.sf(m.Vel[0], 0, 4).sf(m.Vel[1], 0, 4).sf(m.Vel[2], 0, 4)
			l.sf(m.Acc[0], 0, 5).sf(m.Acc[1], 0, 5).sf(m.Acc[2], 0, 5)
		}
		l.str("\n")
	}
	rec("$CLK").sd(1, 0)
	for _, v := range s.Clock {
		l.sf(v, 0, 3)
	}
	l.str("\n")

	trop := func() {
		for i, t := range s.Trop {
			rec("$TROP").sd(i+1, 0).sf(t.X, 0, 4).sf(t.Y, 0, 4).str("\n")
		}
	}
	iono := func() {
		for i := range s.Iono {
			t := &s.Iono[i]
			rec("$ION").ss(t.Sat.String(), 0).sf(coord.ToDeg(t.AzEl.Az), 0, 1).sf(coord.ToDeg(t.AzEl.El), 0, 1)
			l.sf(t.Delay.X, 0, 4).sf(t.Delay.Y, 0, 4).str("\n")
		}
	}
	p := s.PPP
	if p == nil { // RTK は電離層、対流圏の順
		iono()
		trop()
		return l.b
	}
	rec("$ISB")
	for _, v := range p.ISB {
		l.sf(v.X, 0, 3)
	}
	for _, v := range p.ISB {
		l.sf(v.Y, 0, 3)
	}
	l.str("\n")
	trop()
	if g := p.Gradient; g != nil {
		rec("$TRPG").sd(1, 0).sf(g[0].X, 0, 5).sf(g[1].X, 0, 5).sf(g[0].Y, 0, 5).sf(g[1].Y, 0, 5).str("\n")
	}
	rec("$DOP").sd(p.NumDOP, 0).sf(p.DOP.G, 0, 1).sf(p.DOP.P, 0, 1).sf(p.DOP.H, 0, 1).sf(p.DOP.V, 0, 1).str("\n")
	ssr := 0
	if p.SSR {
		ssr = 1
	}
	rec("$SUB").sd(ssr, 0).sd(p.Substitute, 0).str("\n")
	iono()
	return l.b
}

// AppendResiduals は衛星と信号ごとの残差(out-outstat=residual)を書く。
// 解に使った衛星について、先頭から nfreq 個の周波数を書く。
func AppendResiduals(b []byte, t gtime.Time, sats []SatStatus, nfreq int) []byte {
	l := line{b, ","}
	week, tow := t.GPS()
	for i := range sats {
		s := &sats[i]
		if !s.Used {
			continue
		}
		for j := range min(nfreq, len(s.Signals)) {
			g := &s.Signals[j]
			valid := 0
			if g.Valid {
				valid = 1
			}
			l.str("$SAT").sd(week, 0).sf(tow, 0, 3).ss(s.Sat.String(), 0).sd(j+1, 0)
			l.sf(coord.ToDeg(s.AzEl.Az), 0, 1).sf(coord.ToDeg(s.AzEl.El), 0, 1)
			l.sf(g.CodeRes, 0, 4).sf(g.PhaseRes, 0, 4).sd(valid, 0).sf(float64(g.SNR)*0.001, 0, 1)
			l.sd(int(g.Fix), 0).sd(int(g.Slip&3), 0).sd(g.Lock, 0).sd(g.Outage, 0).sd(g.NumSlip, 0).sd(g.NumRej, 0)
			l.str("\n")
		}
	}
	return l.b
}
