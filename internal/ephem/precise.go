package ephem

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// MaxAgePrecise は、精密暦と精密時計を、値のある期間の外で使ってよい時間(s)。
const MaxAgePrecise = 900.0

const (
	numInterp      = 11   // 軌道の補間に使う点の数
	clockExtraStd  = 1e-3 // 最も近い時計の値から1秒離れるごとの誤差(m/s)
	orbitExtraStd2 = 5e-7 // 範囲の外の軌道の誤差(m/s²)
)

// precise は、精密暦と精密時計による状態を求める。
func precise(t gtime.Time, s gnss.Sat, p *navstore.Precise, ants *Antennas) (State, bool) {
	none := State{Health: -1}
	r, clk, vr, vc, ok1 := preciseAt(t, s, p)
	r2, clk2, _, _, ok2 := preciseAt(t.Add(velocityStep), s, p)
	if !ok1 || !ok2 {
		return none, false
	}
	st := State{Var: vr + vc}
	ant := antennaOffset(t, r, s, ants)
	for i := range r {
		st.Pos[i] = r[i] + ant[i]
		st.Vel[i] = (r2[i] - r[i]) / velocityStep
	}
	if clk != 0 {
		st.Clock = clk - relativity(&st)
		st.ClockRate = (clk2 - clk) / velocityStep
	}
	return st, true
}

// preciseAt は、位置(m)、時計(s)、それぞれの分散(m²)を返す。
func preciseAt(t gtime.Time, s gnss.Sat, p *navstore.Precise) (r coord.ECEF, clk, vr, vc float64, ok bool) {
	r, clk, vr, vc, ok = interpolateOrbit(t, s, p.Orbits)
	if !ok {
		return r, 0, 0, 0, false
	}
	// 精密時計のファイルがあれば、軌道のファイルの時計より優先する。
	if c, v, use, ok := interpolateClock(t, s, p.Clocks); use {
		return r, c, vr, v, ok
	}
	return r, clk, vr, vc, true
}

// bracket は、時刻 t をはさむ2点の、前の点の番号を返す。
func bracket(n int, t gtime.Time, time func(int) gtime.Time) int {
	lo, hi := 0, n-1
	for lo < hi {
		if k := (lo + hi) / 2; time(k).Sub(t) < 0 {
			lo = k + 1
		} else {
			hi = k
		}
	}
	return max(lo-1, 0)
}

func outside(t, first, last gtime.Time) bool {
	return t.Sub(first) < -MaxAgePrecise || t.Sub(last) > MaxAgePrecise
}

func interpolateOrbit(t gtime.Time, s gnss.Sat, o []navstore.PreciseOrbit) (r coord.ECEF, clk, vr, vc float64, ok bool) {
	n := len(o)
	if n < numInterp || outside(t, o[0].Time, o[n-1].Time) {
		return r, 0, 0, 0, false
	}
	k := bracket(n, t, func(i int) gtime.Time { return o[i].Time })
	first := min(max(k-numInterp/2, 0), n-numInterp)
	var dt [numInterp]float64
	var y [3][numInterp]float64
	for j := range dt {
		e := &o[first+j]
		q := &e.Sat[s].Pos
		if *q == [3]float64{} {
			return r, 0, 0, 0, false
		}
		dt[j] = e.Time.Sub(t)
		sinl, cosl := math.Sincos(coord.EarthRate * dt[j]) // その時刻から t までの地球の回転
		y[0][j] = float64(cosl*q[0]) - float64(sinl*q[1])
		y[1][j] = float64(sinl*q[0]) + float64(cosl*q[1])
		y[2][j] = q[2]
	}
	for i := range r {
		r[i] = neville(&dt, &y[i])
	}
	a, b := &o[k], &o[k+1]
	ps := a.Sat[s].PosStd
	std := mat.Norm([]float64{float64(ps[0]), float64(ps[1]), float64(ps[2])})
	if d := dt[0]; d > 0 {
		std += float64(orbitExtraStd2 * (d * d) / 2)
	} else if d := dt[numInterp-1]; d < 0 {
		std += float64(orbitExtraStd2 * (d * d) / 2)
	}
	c, cstd, ok := linearClock(t.Sub(a.Time), t.Sub(b.Time), [2]float64{a.Sat[s].Clock, b.Sat[s].Clock},
		[2]float32{a.Sat[s].ClockStd, b.Sat[s].ClockStd})
	if !ok { // 時計の値が無いときも、MALIB は軌道の誤差を時計の誤差に使う
		cstd = std
	}
	return r, c, std * std, cstd * cstd, true
}

// neville は、x=0 での多項式補間の値を求める。
func neville(x, y *[numInterp]float64) float64 {
	v := *y
	for j := 1; j < numInterp; j++ {
		for i := range numInterp - j {
			v[i] = (float64(x[i+j]*v[i]) - float64(x[i]*v[i+1])) / (x[i+j] - x[i])
		}
	}
	return v[0]
}

// interpolateClock は、精密時計のファイルの値を補間する。ファイルが使えないとき、use は false。
func interpolateClock(t gtime.Time, s gnss.Sat, c []navstore.PreciseClock) (clk, variance float64, use, ok bool) {
	n := len(c)
	if n < 2 || outside(t, c[0].Time, c[n-1].Time) {
		return 0, 0, false, false
	}
	k := bracket(n, t, func(i int) gtime.Time { return c[i].Time })
	a, b := &c[k], &c[k+1]
	clk, std, ok := linearClock(t.Sub(a.Time), t.Sub(b.Time), [2]float64{a.Bias[s], b.Bias[s]}, [2]float32{a.Sigma[s], b.Sigma[s]})
	return clk, std * std, true, ok
}

// linearClock は、2点の時計の値 c を直線で補間する。t0、t1 は、それぞれの点からの時間(s)。
func linearClock(t0, t1 float64, c [2]float64, sigma [2]float32) (clk, std float64, ok bool) {
	at := func(i int, dt float64) float64 { return float64(float64(sigma[i])*coord.C) + float64(clockExtraStd*dt) }
	switch {
	case t0 <= 0:
		return c[0], at(0, -t0), c[0] != 0
	case t1 >= 0:
		return c[1], at(1, t1), c[1] != 0
	case c[0] == 0 || c[1] == 0:
		return 0, 0, false
	}
	clk = (float64(c[1]*t0) - float64(c[0]*t1)) / (t0 - t1)
	if t0 < -t1 {
		return clk, at(0, t0), true
	}
	return clk, at(1, math.Abs(t1)), true
}
