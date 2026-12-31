// Package coord は座標変換、衛星の方位と仰角、DOP、ジオイド高を提供する。
//
// 座標は種類ごとに型を分け、取り違えをコンパイル時に見つける。
// 角度は、名前に Deg が付くものを除いて rad。
package coord

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

const (
	Deg        = math.Pi / 180     // 1度(rad)
	ArcSec     = Deg / 3600        // 1秒角(rad)
	C          = 299792458.0       // 光速(m/s)
	EarthRate  = 7.2921151467e-5   // 地球の自転角速度(rad/s、IS-GPS)
	EarthMajor = 6378137.0         // WGS84 の長半径(m)
	Flattening = 1 / 298.257223563 // WGS84 の扁平率
)

const rad2deg = 180 / math.Pi

// ToDeg は rad を度に直す。
func ToDeg(rad float64) float64 { return rad * rad2deg }

// ECEF は地心地球固定座標のベクトル(m、m/s など)。
type ECEF [3]float64

// ENU は局所座標のベクトル。東、北、上の順。
type ENU [3]float64

// Geodetic は測地座標。高さは楕円体高。
type Geodetic struct {
	Lat, Lon float64 // rad
	H        float64 // m
}

// Mat3 は 3×3 行列。列優先で、要素 (i,j) は [i+3*j]。
type Mat3 [9]float64

// AzEl は衛星の方位角(0 以上 2π 未満)と仰角(rad)。
type AzEl struct{ Az, El float64 }

// Sub は a-b を返す。
func (a ECEF) Sub(b ECEF) ECEF { return ECEF{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }

// Norm は長さを返す。
func (a ECEF) Norm() float64 { return mat.Norm(a[:]) }

// Norm は長さを返す。
func (a ENU) Norm() float64 { return mat.Norm(a[:]) }

// Geodetic は測地座標に直す。
func (r ECEF) Geodetic() Geodetic {
	const e2 = Flattening * (2 - Flattening)
	r2 := mat.Dot(r[:2], r[:2])
	z, zk, v := r[2], 0.0, EarthMajor
	for math.Abs(z-zk) >= 1e-4 {
		zk = z
		sinp := z / math.Sqrt(r2+float64(z*z))
		v = EarthMajor / math.Sqrt(1-float64(float64(e2*sinp)*sinp))
		z = r[2] + float64(float64(v*e2)*sinp)
	}
	g := Geodetic{H: math.Sqrt(r2+float64(z*z)) - v}
	switch {
	case r2 > 1e-12:
		g.Lat = math.Atan(z / math.Sqrt(r2))
		g.Lon = math.Atan2(r[1], r[0])
	case r[2] > 0:
		g.Lat = math.Pi / 2
	default:
		g.Lat = -math.Pi / 2
	}
	return g
}

// ECEF は地心地球固定座標に直す。
func (g Geodetic) ECEF() ECEF {
	const e2 = Flattening * (2 - Flattening)
	sinp, cosp := math.Sincos(g.Lat)
	sinl, cosl := math.Sincos(g.Lon)
	v := EarthMajor / math.Sqrt(1-float64(float64(e2*sinp)*sinp))
	return ECEF{
		(v + g.H) * cosp * cosl,
		(v + g.H) * cosp * sinl,
		(float64(v*(1-e2)) + g.H) * sinp,
	}
}

// Rotation は、ECEF のベクトルを g での ENU に直す回転行列を返す。
func (g Geodetic) Rotation() Mat3 {
	sinp, cosp := math.Sincos(g.Lat)
	sinl, cosl := math.Sincos(g.Lon)
	return Mat3{
		-sinl, float64(-sinp * cosl), float64(cosp * cosl),
		cosl, float64(-sinp * sinl), float64(cosp * sinl),
		0, cosp, sinp,
	}
}

// ToENU は ECEF のベクトルを g での ENU に直す。
func (g Geodetic) ToENU(v ECEF) (e ENU) {
	m := g.Rotation()
	mat.Mul(mat.N, mat.N, 3, 1, 3, 1, m[:], v[:], 0, e[:])
	return e
}

// ToECEF は g での ENU のベクトルを ECEF に直す。
func (g Geodetic) ToECEF(e ENU) (v ECEF) {
	m := g.Rotation()
	mat.Mul(mat.T, mat.N, 3, 1, 3, 1, m[:], e[:], 0, v[:])
	return v
}

// CovToENU は ECEF の共分散を g での ENU に直す。
func (g Geodetic) CovToENU(p Mat3) (q Mat3) {
	m := g.Rotation()
	var t Mat3
	mat.Mul(mat.N, mat.N, 3, 3, 3, 1, m[:], p[:], 0, t[:])
	mat.Mul(mat.N, mat.T, 3, 3, 3, 1, t[:], m[:], 0, q[:])
	return q
}

// CovToECEF は g での ENU の共分散を ECEF に直す。
func (g Geodetic) CovToECEF(q Mat3) (p Mat3) {
	m := g.Rotation()
	var t Mat3
	mat.Mul(mat.T, mat.N, 3, 3, 3, 1, m[:], q[:], 0, t[:])
	mat.Mul(mat.N, mat.N, 3, 3, 3, 1, t[:], m[:], 0, p[:])
	return p
}

// Range は衛星 sat と受信機 rcv の幾何距離(m)と、受信機から衛星への単位
// ベクトルを返す。距離には地球の自転の補正(サニャック効果)を含む。
// 衛星位置が地球の内側にあるとき(位置なし)は ok が false になる。
func Range(sat, rcv ECEF) (r float64, e ECEF, ok bool) {
	if sat.Norm() < EarthMajor {
		return 0, e, false
	}
	e = sat.Sub(rcv)
	d := e.Norm()
	for i := range e {
		e[i] /= d
	}
	return d + float64(EarthRate*(float64(sat[0]*rcv[1])-float64(sat[1]*rcv[0])))/C, e, true
}

// AzEl は、g から単位ベクトル e(ECEF)の方向を見た方位角と仰角を返す。
func (g Geodetic) AzEl(e ECEF) AzEl {
	a := AzEl{El: math.Pi / 2}
	if g.H > -EarthMajor {
		enu := g.ToENU(e)
		if mat.Dot(enu[:2], enu[:2]) >= 1e-12 {
			a.Az = math.Atan2(enu[0], enu[1])
		}
		if a.Az < 0 {
			a.Az += 2 * math.Pi
		}
		a.El = math.Asin(enu[2])
	}
	return a
}

// DOP は精度低下率。
type DOP struct{ G, P, H, V float64 }

// ComputeDOP は仰角が elmin 以上の衛星から DOP を求める。
// 4機に満たないか計算できないときは、すべて 0 を返す。
func ComputeDOP(sats []AzEl, elmin float64) DOP {
	h := make([]float64, 0, 4*len(sats))
	for _, a := range sats {
		if a.El < elmin || a.El <= 0 {
			continue
		}
		sinel, cosel := math.Sincos(a.El)
		sinaz, cosaz := math.Sincos(a.Az)
		h = append(h, float64(cosel*sinaz), float64(cosel*cosaz), sinel, 1)
	}
	n := len(h) / 4
	if n < 4 {
		return DOP{}
	}
	var q [16]float64
	mat.Mul(mat.N, mat.T, 4, 4, n, 1, h, h, 0, q[:])
	if mat.Inverse(q[:], 4, nil) != nil {
		return DOP{}
	}
	return DOP{
		G: sqrt0(q[0] + q[5] + q[10] + q[15]),
		P: sqrt0(q[0] + q[5] + q[10]),
		H: sqrt0(q[0] + q[5]),
		V: sqrt0(q[10]),
	}
}

func sqrt0(x float64) float64 {
	if x < 0 || x != x {
		return 0
	}
	return math.Sqrt(x)
}

// DMS は度分秒。負の角度では Deg だけが負になる(-0 を含む)。
type DMS struct{ Deg, Min, Sec float64 }

// pow01 は 0.1 の累乗。C の pow(0.1,n) を丸めた値と同じ。
var pow01 = [...]float64{1, 0.1, 0.010000000000000002, 0.0010000000000000002, 0.00010000000000000002,
	1.0000000000000003e-05, 1.0000000000000004e-06, 1.0000000000000004e-07, 1.0000000000000005e-08,
	1.0000000000000005e-09, 1.0000000000000006e-10, 1.0000000000000006e-11, 1.0000000000000006e-12}

// ToDMS は度を度分秒に直す。秒は小数 digits 桁(0〜12)に四捨五入する。
func ToDMS(deg float64, digits int) DMS {
	a, unit := math.Abs(deg), pow01[min(max(digits, 0), len(pow01)-1)]
	var d DMS
	d.Deg = math.Floor(a)
	a = (a - d.Deg) * 60
	d.Min = math.Floor(a)
	a = (a - d.Min) * 60
	d.Sec = float64(math.Floor(a/unit+0.5) * unit)
	if d.Sec >= 60 {
		d.Sec = 0
		d.Min++
		if d.Min >= 60 {
			d.Min = 0
			d.Deg++
		}
	}
	if deg < 0 {
		d.Deg = -d.Deg
	}
	return d
}

// Degrees は度分秒を度に直す。
func (d DMS) Degrees() float64 {
	v := math.Abs(d.Deg) + d.Min/60 + d.Sec/3600
	if d.Deg < 0 {
		return -v
	}
	return v
}
