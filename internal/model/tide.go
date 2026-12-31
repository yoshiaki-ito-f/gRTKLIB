package model

import (
	"bufio"
	"io"
	"math"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// 万有引力定数と質量の積(m³/s²)。
const (
	gmEarth = 3.986004415e14
	gmSun   = 1.327124e20
	gmMoon  = 4.902801e12
)

// OceanLoading は、海洋荷重による変位の係数。11の分潮(M2、S2、N2、K2、K1、O1、P1、Q1、
// Mf、Mm、Ssa)ごとに、上、西、南の振幅(m)と、同じ順の位相(度)を並べる。
type OceanLoading [11][6]float64

// ReadBLQ は、BLQ 形式のファイルから、観測点 station の海洋荷重の係数を読む。
// 観測点が無ければ nil を返す。
func ReadBLQ(r io.Reader, station string) (*OceanLoading, error) {
	first := func(s string) string {
		if f := strings.Fields(s); len(f) > 0 {
			return strings.ToUpper(f[0])
		}
		return ""
	}
	station = first(station)
	sc := bufio.NewScanner(r)
	row := -1 // 読んでいる行。観測点が見つかるまで -1
	var o OceanLoading
	for sc.Scan() {
		b := sc.Text()
		if strings.HasPrefix(b, "$$") || len(b) < 2 {
			continue
		}
		if row < 0 {
			if name := first(b[2:]); name != "" && name == station {
				row = 0
			}
			continue
		}
		var v [11]float64
		if column.Floats([]byte(b), v[:]) < len(v) {
			continue
		}
		for i := range v {
			o[i][row] = v[i]
		}
		if row++; row == 6 {
			return &o, nil
		}
	}
	return nil, sc.Err()
}

// TideOptions は、潮汐による変位の計算に含めるもの。固体潮汐は常に含める。
type TideOptions struct {
	ERP      coord.ERP
	Ocean    *OceanLoading // nil なら海洋荷重を含めない
	Pole     bool          // 極潮汐
	ZeroTide bool          // 永久変形を除く
}

// Tide は、位置 r の、潮汐による変位(ECEF、m)を返す。
func Tide(utc gtime.Time, r coord.ECEF, opt *TideOptions) (d coord.ECEF) {
	n := r.Norm()
	if n <= 0 {
		return d
	}
	ut1 := utc.Add(opt.ERP.UT1UTC)
	pos := coord.Geodetic{Lat: math.Asin(r[2] / n), Lon: math.Atan2(r[1], r[0])} // 地心緯度
	add := func(v coord.ECEF) {
		for i := range d {
			d[i] += v[i]
		}
	}
	sun, moon, gmst := SunMoon(utc, opt.ERP)
	add(solidTide(sun, moon, pos, gmst, opt.ZeroTide))
	if opt.Ocean != nil {
		add(pos.ToECEF(opt.Ocean.at(ut1)))
	}
	if opt.Pole {
		add(pos.ToECEF(poleTide(ut1, pos, opt.ERP)))
	}
	return d
}

// solidTide は、固体潮汐による変位(IERS Conventions 2003 の7章)を返す。周波数領域の補正は、
// K1 の上下成分だけを含める。
func solidTide(sun, moon coord.ECEF, pos coord.Geodetic, gmst float64, zeroTide bool) (d coord.ECEF) {
	e := pos.Rotation()
	up := [3]float64{e[2], e[5], e[8]}
	d1, d2 := bodyTide(up, sun, gmSun, pos), bodyTide(up, moon, gmMoon, pos)
	sin2l := math.Sin(2 * pos.Lat)
	du := -0.012 * sin2l * math.Sin(gmst+pos.Lon)
	for i := range d {
		d[i] = d1[i] + d2[i] + float64(du*up[i])
	}
	if zeroTide {
		sinl := math.Sin(pos.Lat)
		du, dn := 0.1196*(float64(1.5*sinl*sinl)-0.5), 0.0247*sin2l
		for i := range d {
			d[i] += float64(du*up[i]) + float64(dn*e[1+3*i])
		}
	}
	return d
}

// bodyTide は、1つの天体による固体潮汐の変位を返す。
func bodyTide(up [3]float64, body coord.ECEF, gm float64, pos coord.Geodetic) (d coord.ECEF) {
	const h3, l3 = 0.292, 0.015
	r := body.Norm()
	if r <= 0 {
		return d
	}
	var u [3]float64
	for i := range u {
		u[i] = body[i] / r
	}
	k2 := gm / gmEarth * (coord.EarthMajor * coord.EarthMajor) * (coord.EarthMajor * coord.EarthMajor) / (r * r * r)
	k3 := k2 * coord.EarthMajor / r
	latp, lonp := math.Asin(u[2]), math.Atan2(u[1], u[0])
	cosp := math.Cos(latp)
	sinl, cosl := math.Sincos(pos.Lat)

	// 同位相の分(2次と3次)
	p := (float64(3*sinl*sinl) - 1) / 2
	h2, l2 := 0.6078-float64(0.0006*p), 0.0847+float64(0.0002*p)
	a := float64(u[0]*up[0]) + float64(u[1]*up[1]) + float64(u[2]*up[2])
	dp := k2 * 3 * l2 * a
	du := k2 * (float64(h2*(float64(1.5*a*a)-0.5)) - float64(3*l2*a*a))
	dp += float64(k3 * l3 * (float64(7.5*a*a) - 1.5))
	du += float64(k3 * (float64(h3*(float64(2.5*a*a*a)-float64(1.5*a))) - float64(l3*(float64(7.5*a*a)-1.5)*a)))

	// 位相のずれた分(上下だけ)
	du += float64(3.0 / 4 * 0.0025 * k2 * math.Sin(2*latp) * math.Sin(2*pos.Lat) * math.Sin(pos.Lon-lonp))
	du += float64(3.0 / 4 * 0.0022 * k2 * cosp * cosp * cosl * cosl * math.Sin(2*(pos.Lon-lonp)))
	for i := range d {
		d[i] = float64(dp*u[i]) + float64(du*up[i])
	}
	return d
}

// oceanArgs は、分潮ごとの角速度(rad/s)と、太陽、月、月の近地点の平均黄経、周の係数。
var oceanArgs = [11][5]float64{
	{1.40519e-4, 2, -2, 0, 0},     // M2
	{1.45444e-4, 0, 0, 0, 0},      // S2
	{1.37880e-4, 2, -3, 1, 0},     // N2
	{1.45842e-4, 2, 0, 0, 0},      // K2
	{0.72921e-4, 1, 0, 0, 0.25},   // K1
	{0.67598e-4, 1, -2, 0, -0.25}, // O1
	{0.72523e-4, -1, 0, 0, -0.25}, // P1
	{0.64959e-4, 1, -3, 1, -0.25}, // Q1
	{0.53234e-5, 0, 2, 0, 0},      // Mf
	{0.26392e-5, 0, 1, -1, 0},     // Mm
	{0.03982e-5, 2, 0, 0, 0},      // Ssa
}

// at は、海洋荷重による変位を返す。
func (o *OceanLoading) at(ut1 gtime.Time) coord.ENU {
	c := ut1.Calendar()
	sec := float64(c.Hour)*3600 + float64(c.Min)*60 + c.Sec
	days := gtime.Date(c.Year, c.Month, c.Day, 0, 0, 0).Sub(gtime.Date(1975, 1, 1, 0, 0, 0))/86400 + 1
	t := (27392.500528 + float64(1.000000035*days)) / 36525
	t2 := t * t
	t3 := t2 * t
	arg := [5]float64{
		sec,
		(279.69668 + float64(36000.768930485*t) + float64(3.03e-4*t2)) * deg,
		(270.434358 + float64(481267.88314137*t) - float64(0.001133*t2) + float64(1.9e-6*t3)) * deg,
		(334.329653 + float64(4069.0340329577*t) - float64(0.010325*t2) - float64(1.2e-5*t3)) * deg,
		2 * math.Pi,
	}
	var d [3]float64 // 上、西、南
	for i, k := range oceanArgs {
		a := 0.0
		for j := range k {
			a += float64(arg[j] * k[j])
		}
		for j := range d {
			d[j] += float64(o[i][j] * math.Cos(a-float64(o[i][j+3]*deg)))
		}
	}
	return coord.ENU{-d[1], -d[2], d[0]}
}

// poleTide は、極潮汐による変位(IERS Conventions 2010 の7.1.4節)を返す。
func poleTide(ut1 gtime.Time, pos coord.Geodetic, erp coord.ERP) coord.ENU {
	y := ut1.Sub(gtime.Date(2000, 1, 1, 0, 0, 0)) / 86400 / 365.25
	var xp, yp float64 // 平均の極(ミリ秒角)
	if y < 3653.0/365.25 {
		y2 := y * y
		y3 := y2 * y
		xp = 55.974 + float64(1.8243*y) + float64(0.18413*y2) + float64(0.007024*y3)
		yp = 346.346 + float64(1.7896*y) - float64(0.10729*y2) - float64(0.000908*y3)
	} else {
		xp, yp = 23.513+float64(7.6141*y), 358.891-float64(0.6287*y)
	}
	m1 := erp.XP/coord.ArcSec - float64(xp*1e-3)
	m2 := -erp.YP/coord.ArcSec + float64(yp*1e-3)
	sinl, cosl := math.Sincos(pos.Lon)
	return coord.ENU{
		9e-3 * math.Sin(pos.Lat) * (float64(m1*sinl) - float64(m2*cosl)),
		-9e-3 * math.Cos(2*pos.Lat) * (float64(m1*cosl) + float64(m2*sinl)),
		-33e-3 * math.Sin(2*pos.Lat) * (float64(m1*cosl) + float64(m2*sinl)),
	}
}
