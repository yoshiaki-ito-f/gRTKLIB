package ephem

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// State は、信号を送信したときの衛星の状態。求められなければ位置は 0。
type State struct {
	Pos, Vel  coord.ECEF // m、m/s
	Clock     float64    // 時計のずれ(s)
	ClockRate float64    // s/s
	Var       float64    // 位置と時計の誤差の分散(m²)
	Health    int        // 健康状態。負なら使えない
}

// Antennas は、衛星のアンテナ。添字は gnss.Sat。無い衛星は nil。
type Antennas [gnss.MaxSat + 1]*model.Antenna

// Block は、衛星のアンテナの型名を返す。
func (a *Antennas) Block(s gnss.Sat) string {
	if a == nil || a[s] == nil {
		return ""
	}
	return a[s].Type
}

// Options は、衛星の状態の求め方。
type Options struct {
	Mode     config.EphMode
	Role     navstore.Role // SSR の使いみち
	Antennas *Antennas     // nil なら、アンテナの位置を補正しない
}

// 精密な時計が無く、放送暦の時計で代えたときの誤差(m)。
const broadcastClockStd = 30.0

// Satellites は、観測ごとに、信号を送信したときの衛星の状態を求める。at は暦を選ぶ時刻。
// dst の配列を使い回す。
func Satellites(dst []State, at gtime.Time, obs []gnss.Observation, nav navstore.View, opt *Options) []State {
	dst = dst[:0]
	for i := range obs {
		dst = append(dst, satellite(at, &obs[i], nav, opt))
	}
	return dst
}

func satellite(at gtime.Time, o *gnss.Observation, nav navstore.View, opt *Options) State {
	var pr float64
	for j := 0; j < gnss.NumFreq && pr == 0; j++ {
		pr = o.Signal[j].Range
	}
	if pr == 0 {
		return State{}
	}
	t := o.Time.Add(-pr / coord.C)
	clk, ok := broadcastClock(t, at, o.Sat, nav)
	if !ok {
		return State{}
	}
	t = t.Add(-clk)
	st, ok := At(t, at, o.Sat, nav, opt)
	if ok && st.Clock == 0 {
		if clk, ok := broadcastClock(t, at, o.Sat, nav); ok {
			st.Clock, st.ClockRate, st.Var = clk, 0, broadcastClockStd*broadcastClockStd
		}
	}
	return st
}

// At は、時刻 t の衛星の状態を求める。at は暦を選ぶ時刻。
func At(t, at gtime.Time, s gnss.Sat, nav navstore.View, opt *Options) (State, bool) {
	switch opt.Mode {
	case config.EphBroadcast:
		return broadcast(t, at, s, -1, nav)
	case config.EphSSRAPC, config.EphSSRCOM:
		return corrected(t, at, s, nav, opt)
	case config.EphPrecise:
		if p := nav.Precise(); p != nil {
			if st, ok := precise(t, s, p, opt.Antennas); ok {
				return st, true
			}
		}
	}
	return State{Health: -1}, false
}

// SSR を使う条件。
const (
	maxAgeSSR      = 60.0 // s
	maxAgeHighRate = 10.0 // s
	maxOrbitSSR    = 10.0 // m
	maxClockSSR    = 1e-6 * coord.C
)

func ssrVariance(ura int) float64 {
	switch {
	case ura <= 0:
		return 0.15 * 0.15
	case ura >= 63:
		return 5.4665 * 5.4665
	}
	std := (float64(math.Pow(3, float64(ura>>3&7))*(1+float64(ura&7)/4)) - 1) * 1e-3
	return std * std
}

// corrected は、放送暦を SSR で補正した状態を求める。
func corrected(t, at gtime.Time, s gnss.Sat, nav navstore.View, opt *Options) (State, bool) {
	c := nav.SSR(opt.Role, s)
	if c == nil || c.Time[navstore.SSROrbit].IsZero() || c.Time[navstore.SSRClock].IsZero() {
		return State{}, false
	}
	none := State{Health: -1}
	t1, t2, t3 := t.Sub(c.Time[navstore.SSROrbit]), t.Sub(c.Time[navstore.SSRClock]), t.Sub(c.Time[navstore.SSRHighRateClock])
	if c.IOD[navstore.SSROrbit] != c.IOD[navstore.SSRClock] || math.Abs(t1) > maxAgeSSR || math.Abs(t2) > maxAgeSSR {
		return none, false
	}
	// 補正の基準時刻は、更新間隔の中央。
	if u := c.Interval[navstore.SSROrbit]; u >= 1 {
		t1 -= u / 2
	}
	if u := c.Interval[navstore.SSRClock]; u >= 1 {
		t2 -= u / 2
	}
	var deph [3]float64
	for i := range deph {
		deph[i] = c.Orbit[i] + float64(c.OrbitRate[i]*t1)
	}
	dclk := c.Clock[0] + float64(c.Clock[1]*t2) + float64(c.Clock[2]*t2*t2)
	if c.IOD[navstore.SSROrbit] == c.IOD[navstore.SSRHighRateClock] && !c.Time[navstore.SSRHighRateClock].IsZero() &&
		math.Abs(t3) < maxAgeHighRate {
		dclk += c.HighRateClock
	}
	if mat.Norm(deph[:]) > maxOrbitSSR || math.Abs(dclk) > maxClockSSR {
		return none, false
	}
	st, ok := broadcast(t, at, s, c.IODE, nav)
	if !ok {
		return st, false
	}
	switch s.System() {
	case gnss.GPS, gnss.Galileo, gnss.QZSS, gnss.BeiDou:
		e, ok := nav.Ephemeris(s, at, c.IODE)
		if !ok {
			return st, false
		}
		tk := t.Sub(e.Toc)
		st.Clock = e.F0 + float64(e.F1*tk) + float64(e.F2*tk*tk)
		st.ClockRate = e.F1 + float64(2*e.F2*tk)
		st.Clock -= relativity(&st)
	}
	along, ok1 := mat.Normalize3(st.Vel)
	cross, ok2 := mat.Normalize3(mat.Cross3(st.Pos, st.Vel))
	if !ok1 || !ok2 {
		return none, false
	}
	radial := mat.Cross3(along, cross)
	var ant [3]float64
	if opt.Mode == config.EphSSRCOM {
		ant = antennaOffset(t, st.Pos, s, opt.Antennas)
	}
	for i := range st.Pos {
		st.Pos[i] += -(float64(radial[i]*deph[0]) + float64(along[i]*deph[1]) + float64(cross[i]*deph[2])) + ant[i]
	}
	st.Clock += dclk / coord.C
	st.Var = ssrVariance(c.URA)
	return st, true
}

// relativity は、軌道が円でないことによる時計のずれ(s)を返す。
func relativity(st *State) float64 {
	return 2 * mat.Dot(st.Pos[:], st.Vel[:]) / coord.C / coord.C
}

// antennaOffset は、衛星の重心から、第1と第2周波数の電離層フリー結合の位相中心までの
// ベクトル(ECEF、m)を返す。
func antennaOffset(t gtime.Time, r coord.ECEF, s gnss.Sat, ants *Antennas) (d [3]float64) {
	if ants == nil || ants[s] == nil {
		return d
	}
	a := ants[s]
	sys := s.SystemOf(a.Type)
	a1, a2 := gnss.AntennaIndex(sys, 0), gnss.AntennaIndex(sys, 1)
	if a1 < 0 || a2 < 0 {
		return d
	}
	sun, _, _ := model.SunMoon(gtime.GPSToUTC(t), coord.ERP{})
	ez, ok1 := mat.Normalize3([3]float64{-r[0], -r[1], -r[2]})
	es, ok2 := mat.Normalize3(sun.Sub(r))
	ey, ok3 := mat.Normalize3(mat.Cross3(ez, es))
	if !ok1 || !ok2 || !ok3 {
		return d
	}
	ex := mat.Cross3(ey, ez)
	f1, f2 := gnss.BandFrequency(sys, 0, 0), gnss.BandFrequency(sys, 1, 0)
	g1, g2 := f1*f1, f2*f2
	c1, c2 := g1/(g1-g2), -g2/(g1-g2)
	for i := range d {
		at := func(o *[3]float64) float64 {
			return float64(o[0]*ex[i]) + float64(o[1]*ey[i]) + float64(o[2]*ez[i])
		}
		d[i] = float64(c1*at(&a.Offset[a1])) + float64(c2*at(&a.Offset[a2]))
	}
	return d
}
