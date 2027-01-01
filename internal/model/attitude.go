package model

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

// Attitude は、衛星に固定した X 軸と Y 軸の向き(ECEF の単位ベクトル)。
type Attitude struct{ X, Y [3]float64 }

func clampCos(x float64) float64 { return min(max(x, -1), 1) }

// NominalAttitude は、太陽電池板を太陽に向ける標準の姿勢を返す。pos と vel は衛星の位置と
// 速度、sun は太陽の位置。
func NominalAttitude(pos, vel, sun coord.ECEF) (a Attitude, ok bool) {
	vel[0] -= float64(coord.EarthRate * pos[1]) // 慣性系での速度
	vel[1] += float64(coord.EarthRate * pos[0])
	n := mat.Cross3(pos, vel)
	es, ok1 := mat.Normalize3(pos)
	esun, ok2 := mat.Normalize3(sun)
	en, ok3 := mat.Normalize3(n)
	ep, ok4 := mat.Normalize3(mat.Cross3(sun, n))
	if !ok1 || !ok2 || !ok3 || !ok4 {
		return a, false
	}
	// beta は軌道面から見た太陽の高度、mu は軌道上の真夜中の点からの角度。
	beta := math.Pi/2 - math.Acos(mat.Dot(esun[:], en[:]))
	e := math.Acos(mat.Dot(es[:], ep[:]))
	if mat.Dot(es[:], esun[:]) <= 0 {
		e = -e
	}
	mu := math.Pi/2 + e
	if mu < -math.Pi/2 {
		mu += 2 * math.Pi
	} else if mu >= math.Pi/2 {
		mu -= 2 * math.Pi
	}
	yaw := math.Pi
	if math.Abs(beta) >= 1e-12 || math.Abs(mu) >= 1e-12 {
		yaw += math.Atan2(-math.Tan(beta), math.Sin(mu))
	}
	ex := mat.Cross3(en, es)
	siny, cosy := math.Sincos(yaw)
	for i := range 3 {
		a.X[i] = float64(-siny*en[i]) + float64(cosy*ex[i])
		a.Y[i] = float64(-cosy*en[i]) - float64(siny*ex[i])
	}
	return a, true
}

// PhaseWindup は、位相の巻き込み(cycle)を返す。last は前回の値で、それに最も近い値を選ぶ。
func PhaseWindup(sat, rcv coord.ECEF, a *Attitude, last float64) (float64, bool) {
	ek, ok := mat.Normalize3(rcv.Sub(sat))
	if !ok {
		return last, false
	}
	e := rcv.Geodetic().Rotation()
	xr := [3]float64{e[1], e[4], e[7]}    // 北
	yr := [3]float64{-e[0], -e[3], -e[6]} // 西
	ks, kr := mat.Cross3(ek, a.Y), mat.Cross3(ek, yr)
	ds, dr := mat.Dot(ek[:], a.X[:]), mat.Dot(ek[:], xr[:])
	var s, r [3]float64
	for i := range 3 {
		s[i] = a.X[i] - float64(ek[i]*ds) - ks[i]
		r[i] = xr[i] - float64(ek[i]*dr) + kr[i]
	}
	ph := math.Acos(clampCos(mat.Dot(s[:], r[:])/mat.Norm(s[:])/mat.Norm(r[:]))) / 2 / math.Pi
	c := mat.Cross3(s, r)
	if mat.Dot(ek[:], c[:]) < 0 {
		ph = -ph
	}
	return ph + math.Floor(last-ph+0.5), true
}

// NadirAngle は、衛星から見た、地心の方向と受信機の方向の間の角度(rad)を返す。
func NadirAngle(sat, rcv coord.ECEF) (float64, bool) {
	eu, ok1 := mat.Normalize3(rcv.Sub(sat))
	ez, ok2 := mat.Normalize3([3]float64{-sat[0], -sat[1], -sat[2]})
	return math.Acos(clampCos(mat.Dot(eu[:], ez[:]))), ok1 && ok2
}

// Eclipsed は、衛星が地球の影に入っているかどうかを返す。影は円柱とみなす。
func Eclipsed(sat, sun coord.ECEF) bool {
	r := sat.Norm()
	es, ok := mat.Normalize3(sun)
	if r <= 0 || !ok {
		return false
	}
	a := math.Acos(clampCos(mat.Dot(sat[:], es[:]) / r))
	return a >= math.Pi/2 && r*math.Sin(a) <= coord.EarthMajor
}
