// Package ephem は、放送暦、SSR、精密暦から衛星の位置と時計を計算する。
package ephem

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// 地球の重力定数(m³/s²)と自転角速度(rad/s)。系ごとに値が違う。
const (
	muGPS   = 3.9860050e14
	muGLO   = 3.9860044e14
	muGAL   = 3.986004418e14 // BeiDou も同じ
	rateGLO = 7.292115e-5    // BeiDou も同じ
	reGLO   = 6378136.0
	j2GLO   = 1.0826257e-3

	sin5 = -0.0871557427476582 // sin(-5°)
	cos5 = 0.9961946980917456

	velocityStep = 1e-3 // 速度を差分で求めるときの時間差(s)
)

// uraStd は、URA の番号ごとの標準偏差(m)。IS-GPS-200 20.3.3.3.1.1。
var uraStd = [15]float64{2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24, 48, 96, 192, 384, 768, 1536, 3072, 6144}

func uraVariance(sys gnss.System, i int) float64 {
	var s float64
	u := float64(i)
	switch {
	case sys != gnss.Galileo && i >= 0 && i < len(uraStd):
		s = uraStd[i]
	case sys != gnss.Galileo:
		s = 6144
	case i <= 49:
		s = u * 0.01
	case i <= 74:
		s = 0.5 + float64((u-50)*0.02)
	case i <= 99:
		s = 1 + float64((u-75)*0.04)
	case i <= 125:
		s = 2 + float64((u-100)*0.16)
	default: // 精度の保証なし
		s = 500
	}
	return s * s
}

// clockBias は、衛星時計の多項式を、時計の進みを考えて解く。relativity は含まない。
func clockBias(dt, f0, f1, f2 float64) float64 {
	poly := func(t float64) float64 { return f0 + float64(f1*t) + float64(f2*t*t) }
	t := dt
	for range 2 {
		t = dt - poly(t)
	}
	return poly(t)
}

// broadcastPosition は、放送暦による位置(m)、相対論補正を含む時計のずれ(s)、
// 誤差の分散(m²)を返す。
func broadcastPosition(t gtime.Time, e *navstore.Ephemeris) (r coord.ECEF, clk, variance float64, ok bool) {
	if e.A <= 0 {
		return r, 0, 0, true
	}
	sys := e.Sat.System()
	mu, rate := muGPS, coord.EarthRate
	switch sys {
	case gnss.Galileo:
		mu = muGAL
	case gnss.BeiDou:
		mu, rate = muGAL, rateGLO
	}
	tk := t.Sub(e.Toe)
	m := e.M0 + float64((math.Sqrt(mu/(e.A*e.A*e.A))+e.DeltaN)*tk)
	ek, last := m, 0.0
	n := 0
	for ; math.Abs(ek-last) > 1e-13 && n < 30; n++ {
		last = ek
		ek -= (ek - float64(e.E*math.Sin(ek)) - m) / (1 - float64(e.E*math.Cos(ek)))
	}
	if n >= 30 || ek != ek {
		return r, 0, 0, false
	}
	sinE, cosE := math.Sincos(ek)
	u := math.Atan2(math.Sqrt(1-float64(e.E*e.E))*sinE, cosE-e.E) + e.Omega
	rad := e.A * (1 - float64(e.E*cosE))
	inc := e.I0 + float64(e.IDot*tk)
	sin2u, cos2u := math.Sincos(2 * u)
	u += float64(e.Cus*sin2u) + float64(e.Cuc*cos2u)
	rad += float64(e.Crs*sin2u) + float64(e.Crc*cos2u)
	inc += float64(e.Cis*sin2u) + float64(e.Cic*cos2u)
	sinu, cosu := math.Sincos(u)
	x, y := rad*cosu, rad*sinu
	sini, cosi := math.Sincos(inc)

	if prn := e.Sat.PRN(); sys == gnss.BeiDou && (prn <= 5 || prn >= 59) { // 静止衛星
		sinO, cosO := math.Sincos(e.OMG0 + float64(e.OMGDot*tk) - float64(rate*e.Toes))
		xg := float64(x*cosO) - float64(y*cosi*sinO)
		yg := float64(x*sinO) + float64(y*cosi*cosO)
		zg := y * sini
		sino, coso := math.Sincos(rate * tk)
		r[0] = float64(xg*coso) + float64(yg*sino*cos5) + float64(zg*sino*sin5)
		r[1] = float64(-xg*sino) + float64(yg*coso*cos5) + float64(zg*coso*sin5)
		r[2] = float64(-yg*sin5) + float64(zg*cos5)
	} else {
		sinO, cosO := math.Sincos(e.OMG0 + float64((e.OMGDot-rate)*tk) - float64(rate*e.Toes))
		r[0] = float64(x*cosO) - float64(y*cosi*sinO)
		r[1] = float64(x*sinO) + float64(y*cosi*cosO)
		r[2] = y * sini
	}
	tk = t.Sub(e.Toc)
	clk = e.F0 + float64(e.F1*tk) + float64(e.F2*tk*tk)
	clk -= 2 * math.Sqrt(mu*e.A) * e.E * sinE / (coord.C * coord.C)
	return r, clk, uraVariance(sys, e.SVA), true
}

// glonassDerivative は、GLONASS の運動方程式(ICD A.3.1.2)。
func glonassDerivative(x *[6]float64, acc *[3]float64) (d [6]float64) {
	r2 := float64(x[2]*x[2]) + float64(x[1]*x[1]) + float64(x[0]*x[0])
	if r2 <= 0 {
		return d
	}
	r3 := r2 * math.Sqrt(r2)
	const omg2 = rateGLO * rateGLO
	a := 1.5 * j2GLO * muGLO * (reGLO * reGLO) / r2 / r3
	b := 5 * x[2] * x[2] / r2
	c := -muGLO/r3 - float64(a*(1-b))
	d[0], d[1], d[2] = x[3], x[4], x[5]
	d[3] = float64((c+omg2)*x[0]) + float64(2*rateGLO*x[4]) + acc[0]
	d[4] = float64((c+omg2)*x[1]) - float64(2*rateGLO*x[3]) + acc[1]
	d[5] = float64((c-float64(2*a))*x[2]) + acc[2]
	return d
}

// glonassStep は、ルンゲ・クッタ法で t 秒進める。
func glonassStep(t float64, x *[6]float64, acc *[3]float64) {
	next := func(k *[6]float64, h float64) (w [6]float64) {
		for i := range w {
			w[i] = x[i] + float64(k[i]*h)
		}
		return w
	}
	k1 := glonassDerivative(x, acc)
	w := next(&k1, t/2)
	k2 := glonassDerivative(&w, acc)
	w = next(&k2, t/2)
	k3 := glonassDerivative(&w, acc)
	w = next(&k3, t)
	k4 := glonassDerivative(&w, acc)
	for i := range x {
		x[i] += (k1[i] + float64(2*k2[i]) + float64(2*k3[i]) + k4[i]) * t / 6
	}
}

func glonassPosition(t gtime.Time, e *navstore.GLOEphemeris) (r coord.ECEF, clk, variance float64) {
	const step = 60.0
	dt := t.Sub(e.Toe)
	clk = -e.TauN + float64(e.GammaN*dt)
	x := [6]float64{e.Pos[0], e.Pos[1], e.Pos[2], e.Vel[0], e.Vel[1], e.Vel[2]}
	for math.Abs(dt) > 1e-9 {
		h := math.Copysign(min(step, math.Abs(dt)), dt)
		glonassStep(h, &x, &e.Acc)
		dt -= h
	}
	return coord.ECEF(x[:3]), clk, 5 * 5
}

func sbasPosition(t gtime.Time, e *navstore.SBASEphemeris) (r coord.ECEF, clk, variance float64) {
	dt := t.Sub(e.T0)
	for i := range r {
		r[i] = e.Pos[i] + float64(e.Vel[i]*dt) + float64(e.Acc[i]*dt*dt/2)
	}
	return r, e.Af0 + float64(e.Af1*dt), uraVariance(gnss.SBAS, e.SVA)
}

// broadcastClock は、放送暦による時計のずれ(s)を返す。相対論補正は含まない。
// at は暦を選ぶ時刻。
func broadcastClock(t, at gtime.Time, s gnss.Sat, nav navstore.View) (float64, bool) {
	switch s.System() {
	case gnss.GLONASS:
		if e, ok := nav.GLOEphemeris(s, at, -1); ok {
			return clockBias(t.Sub(e.Toe), -e.TauN, e.GammaN, 0), true
		}
	case gnss.SBAS:
		if e, ok := nav.SBASEphemeris(s, at); ok {
			return clockBias(t.Sub(e.T0), e.Af0, e.Af1, 0), true
		}
	default:
		if e, ok := nav.Ephemeris(s, at, -1); ok {
			return clockBias(t.Sub(e.Toc), e.F0, e.F1, e.F2), true
		}
	}
	return 0, false
}

// broadcast は、放送暦による衛星の状態を求める。iode が負でなければ、その番号の暦を使う。
func broadcast(t, at gtime.Time, s gnss.Sat, iode int, nav navstore.View) (State, bool) {
	var pos func(gtime.Time) (coord.ECEF, float64, float64, bool)
	st := State{Health: -1}
	switch s.System() {
	case gnss.GLONASS:
		e, ok := nav.GLOEphemeris(s, at, iode)
		if !ok {
			return st, false
		}
		st.Health = e.SVH
		pos = func(t gtime.Time) (coord.ECEF, float64, float64, bool) {
			r, c, v := glonassPosition(t, e)
			return r, c, v, true
		}
	case gnss.SBAS:
		e, ok := nav.SBASEphemeris(s, at)
		if !ok {
			return st, false
		}
		st.Health = e.SVH
		pos = func(t gtime.Time) (coord.ECEF, float64, float64, bool) {
			r, c, v := sbasPosition(t, e)
			return r, c, v, true
		}
	default:
		e, ok := nav.Ephemeris(s, at, iode)
		if !ok {
			return st, false
		}
		st.Health = e.SVH
		pos = func(t gtime.Time) (coord.ECEF, float64, float64, bool) { return broadcastPosition(t, e) }
	}
	r, clk, v, ok := pos(t)
	r2, clk2, _, ok2 := pos(t.Add(velocityStep))
	if !ok || !ok2 {
		return State{Health: -1}, false
	}
	st.Pos, st.Clock, st.Var = r, clk, v
	for i := range r {
		st.Vel[i] = (r2[i] - r[i]) / velocityStep
	}
	st.ClockRate = (clk2 - clk) / velocityStep
	return st, true
}
