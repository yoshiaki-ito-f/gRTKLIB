package model

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// ionoHeight は、電離層を1枚の面とみなすときの高さ(m)。
const ionoHeight = 350000.0

// klobucharDefault は、係数が無いときに使う 2004-01-01 の値。
var klobucharDefault = [8]float64{0.1118e-07, -0.7451e-08, -0.5961e-07, 0.1192e-06, 0.1167e+06, -0.2294e+06, -0.1311e+06, 0.1049e+07}

// Klobuchar は、放送された係数による L1 の電離層遅延(m)を返す。
// c は alpha 4個と beta 4個。すべて 0 なら既定の値を使う。
func Klobuchar(t gtime.Time, c *[8]float64, pos coord.Geodetic, a coord.AzEl) float64 {
	if pos.H < -1e3 || a.El <= 0 {
		return 0
	}
	if *c == ([8]float64{}) {
		c = &klobucharDefault
	}
	// 角度の単位は半円。
	psi := 0.0137/(a.El/math.Pi+0.11) - 0.022
	phi := pos.Lat/math.Pi + float64(psi*math.Cos(a.Az))
	phi = min(max(phi, -0.416), 0.416)
	lam := pos.Lon/math.Pi + psi*math.Sin(a.Az)/math.Cos(phi*math.Pi)
	phi += float64(0.064 * math.Cos((lam-1.617)*math.Pi)) // 地磁気緯度

	_, tow := t.GPS()
	tt := float64(43200*lam) + tow
	tt -= float64(math.Floor(tt/86400) * 86400)

	low := 0.53 - a.El/math.Pi
	slant := 1 + float64(16*low*low*low)
	poly := func(c []float64) float64 {
		return c[0] + float64(phi*(c[1]+float64(phi*(c[2]+float64(phi*c[3])))))
	}
	amp, per := max(poly(c[:4]), 0), max(poly(c[4:]), 72000)
	x := 2 * math.Pi * (tt - 50400) / per
	delay := 5e-9
	if math.Abs(x) < 1.57 {
		delay += float64(amp * (1 + float64(x*x*(-0.5+x*x/24))))
	}
	return coord.C * slant * delay
}

// IonosphereMapping は、鉛直の電離層遅延に掛けて斜めの遅延にする係数を返す。
func IonosphereMapping(pos coord.Geodetic, a coord.AzEl) float64 {
	if pos.H >= ionoHeight {
		return 1
	}
	return 1 / math.Cos(math.Asin((coord.EarthMajor+pos.H)/(coord.EarthMajor+ionoHeight)*math.Sin(math.Pi/2-a.El)))
}

// PiercePoint は、半径 re(m)の球の上空 h(m)の面を視線が通る点の緯度と経度(rad)と、
// その面での斜めの係数を返す。
func PiercePoint(pos coord.Geodetic, a coord.AzEl, re, h float64) (lat, lon, slant float64) {
	rp := re / (re + h) * math.Cos(a.El)
	ap := math.Pi/2 - a.El - math.Asin(rp)
	sinap, cosap := math.Sincos(ap)
	tanap := math.Tan(ap)
	sinaz, cosaz := math.Sincos(a.Az)
	lat = math.Asin(float64(math.Sin(pos.Lat)*cosap) + float64(math.Cos(pos.Lat)*sinap*cosaz))
	d := math.Asin(sinap * sinaz / math.Cos(lat))
	if (pos.Lat > 70*deg && tanap*cosaz > math.Tan(math.Pi/2-pos.Lat)) ||
		(pos.Lat < -70*deg && -tanap*cosaz > math.Tan(math.Pi/2+pos.Lat)) {
		lon = pos.Lon + math.Pi - d // 極を越える
	} else {
		lon = pos.Lon + d
	}
	return lat, lon, 1 / math.Sqrt(1-float64(rp*rp))
}
