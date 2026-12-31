package model

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Saastamoinen は、標準大気での対流圏遅延(m)を返す。humidity は相対湿度(0〜1)。
func Saastamoinen(pos coord.Geodetic, a coord.AzEl, humidity float64) float64 {
	if pos.H < -100 || pos.H > 1e4 || a.El <= 0 {
		return 0
	}
	h := max(pos.H, 0)
	pres := 1013.25 * math.Pow(1-float64(2.2557e-5*h), 5.2568)
	temp := 15 - float64(6.5e-3*h) + 273.16
	e := 6.108 * humidity * math.Exp((float64(17.15*temp)-4684)/(temp-38.45))
	cosz := math.Cos(math.Pi/2 - a.El)
	dry := 0.0022768 * pres / (1 - float64(0.00266*math.Cos(2*pos.Lat)) - float64(0.00028*h/1e3)) / cosz
	wet := 0.002277 * (1255/temp + 0.05) * e / cosz
	return dry + wet
}

// nmf は、Niell の写像関数の係数。緯度 15、30、45、60、75 度の値。
var nmf = struct{ avg, amp, wet [3][5]float64 }{
	avg: [3][5]float64{
		{1.2769934e-3, 1.2683230e-3, 1.2465397e-3, 1.2196049e-3, 1.2045996e-3},
		{2.9153695e-3, 2.9152299e-3, 2.9288445e-3, 2.9022565e-3, 2.9024912e-3},
		{62.610505e-3, 62.837393e-3, 63.721774e-3, 63.824265e-3, 64.258455e-3},
	},
	amp: [3][5]float64{
		{0, 1.2709626e-5, 2.6523662e-5, 3.4000452e-5, 4.1202191e-5},
		{0, 2.1414979e-5, 3.0160779e-5, 7.2562722e-5, 11.723375e-5},
		{0, 9.0128400e-5, 4.3497037e-5, 84.795348e-5, 170.37206e-5},
	},
	wet: [3][5]float64{
		{5.8021897e-4, 5.6794847e-4, 5.8118019e-4, 5.9727542e-4, 6.1641693e-4},
		{1.4275268e-3, 1.5138625e-3, 1.4572752e-3, 1.5007428e-3, 1.7599082e-3},
		{4.3472961e-2, 4.6729510e-2, 4.3908931e-2, 4.4626982e-2, 5.4736038e-2},
	},
}

// interpLat は、15度ごとの表を緯度 lat(度、0 以上)で補間する。
func interpLat(c *[5]float64, lat float64) float64 {
	i := int(lat / 15)
	switch {
	case i < 1:
		return c[0]
	case i > 4:
		return c[4]
	}
	return float64(c[i-1]*(1-lat/15+float64(i))) + float64(c[i]*(lat/15-float64(i)))
}

func mapping(el float64, c [3]float64) float64 {
	s := math.Sin(el)
	return (1 + c[0]/(1+c[1]/(1+c[2]))) / (s + c[0]/(s+c[1]/(s+c[2])))
}

// heightCorrection は、乾燥分の写像関数に加える、高さ h(m)による補正(Niell 1996)を返す。
func heightCorrection(el, h float64) float64 {
	return (1/math.Sin(el) - mapping(el, [3]float64{2.53e-5, 5.49e-3, 1.14e-3})) * h / 1e3
}

// TroposphereMapping は、Niell の写像関数の乾燥分と湿潤分を返す。
func TroposphereMapping(t gtime.Time, pos coord.Geodetic, a coord.AzEl) (dry, wet float64) {
	if pos.H < -1000 || pos.H > 20000 || a.El <= 0 {
		return 0, 0
	}
	lat := coord.ToDeg(pos.Lat)
	y := (t.DayOfYear() - 28) / 365.25
	if lat < 0 { // 南半球は季節が逆になる
		y += 0.5
		lat = -lat
	}
	cosy := math.Cos(2 * math.Pi * y)
	var ah, aw [3]float64
	for i := range 3 {
		ah[i] = interpLat(&nmf.avg[i], lat) - float64(interpLat(&nmf.amp[i], lat)*cosy)
		aw[i] = interpLat(&nmf.wet[i], lat)
	}
	return mapping(a.El, ah) + heightCorrection(a.El, pos.H), mapping(a.El, aw)
}

// mops は、SBAS の対流圏モデルの気象値。緯度 15、30、45、60、75 度の、気圧(hPa)、気温(K)、
// 水蒸気圧(hPa)、気温減率(K/m)、水蒸気減率の平均と、それぞれの季節変化の振幅。
var mops = [5][10]float64{
	{1013.25, 299.65, 26.31, 6.30e-3, 2.77, 0, 0, 0, 0, 0},
	{1017.25, 294.15, 21.79, 6.05e-3, 3.15, -3.75, 7, 8.85, 0.25e-3, 0.33},
	{1015.75, 283.15, 11.66, 5.58e-3, 2.57, -2.25, 11, 7.24, 0.32e-3, 0.46},
	{1011.75, 272.15, 6.78, 5.39e-3, 1.81, -1.75, 15, 5.36, 0.81e-3, 0.74},
	{1013.00, 263.65, 4.11, 4.53e-3, 1.55, -0.50, 14.5, 3.39, 0.62e-3, 0.30},
}

// ZenithDelay は、SBAS(MOPS)のモデルによる天頂の対流圏遅延(m)を返す。推定の初期値に使う。
func ZenithDelay(t gtime.Time, pos coord.Geodetic) float64 {
	const k1, k2, rd, gm, g = 77.604, 382000.0, 287.054, 9.784, 9.80665
	if pos.H < -100 || pos.H > 10000 {
		return 0
	}
	lat, day := math.Abs(coord.ToDeg(pos.Lat)), 28.0
	if pos.Lat < 0 {
		day = 211
	}
	cosy := math.Cos(2 * math.Pi * (t.DayOfYear() - day) / 365.25)
	var m [5]float64
	for i := range m {
		var c [5]float64
		var a [5]float64
		for j := range mops {
			c[j], a[j] = mops[j][i], mops[j][i+5]
		}
		m[i] = interpLat(&c, lat) - float64(interpLat(&a, lat)*cosy)
	}
	zh := 1e-6 * k1 * rd * m[0] / gm
	zw := 1e-6 * k2 * rd / (float64(gm*(m[4]+1)) - float64(m[3]*rd)) * m[2] / m[1]
	base := 1 - float64(m[3]*pos.H)/m[1]
	zh *= math.Pow(base, g/(rd*m[3]))
	zw *= math.Pow(base, (m[4]+1)*g/(rd*m[3])-1)
	return (zh + zw) * (1.001 / math.Sqrt(0.002001+1))
}
