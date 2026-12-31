// Package model は、観測に含まれる誤差のモデル(対流圏、電離層、アンテナ)と、
// それに使う太陽と月の位置を計算する。
package model

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

const (
	deg = coord.Deg
	au  = 149597870691.0 // 天文単位(m)
)

// SunMoon は、太陽と月の位置(ECEF、m)とグリニッジ平均恒星時(rad)を返す。
// 時刻は UTC。
func SunMoon(utc gtime.Time, erp coord.ERP) (sun, moon coord.ECEF, gmst float64) {
	s, m := sunMoonECI(utc.Add(erp.UT1UTC))
	u, gmst := coord.ECIToECEF(utc, erp)
	return coord.ECEF(u.Apply(s)), coord.ECEF(u.Apply(m)), gmst
}

func sunMoonECI(ut1 gtime.Time) (sun, moon [3]float64) {
	t := ut1.Sub(gtime.Date(2000, 1, 1, 12, 0, 0)) / 86400 / 36525
	f := coord.AstroArgs(t)
	sine, cose := math.Sincos((23.439291 - float64(0.0130042*t)) * deg) // 黄道傾斜角

	ms := (357.5277233 + float64(35999.05034*t)) * deg
	ls := 280.460 + float64(36000.770*t) + float64(1.914666471*math.Sin(ms)) + float64(0.019994643*math.Sin(2*ms))
	rs := au * (1.000140612 - float64(0.016708617*math.Cos(ms)) - float64(0.000139589*math.Cos(2*ms)))
	sinl, cosl := math.Sincos(ls * deg)
	sun = [3]float64{rs * cosl, rs * cose * sinl, rs * sine * sinl}

	lm := 218.32 + float64(481267.883*t) + float64(6.29*math.Sin(f[0])) - float64(1.27*math.Sin(f[0]-2*f[3])) +
		float64(0.66*math.Sin(2*f[3])) + float64(0.21*math.Sin(2*f[0])) - float64(0.19*math.Sin(f[1])) - float64(0.11*math.Sin(2*f[2]))
	pm := float64(5.13*math.Sin(f[2])) + float64(0.28*math.Sin(f[0]+f[2])) - float64(0.28*math.Sin(f[2]-f[0])) -
		float64(0.17*math.Sin(f[2]-2*f[3]))
	rm := coord.EarthMajor / math.Sin((0.9508+float64(0.0518*math.Cos(f[0]))+float64(0.0095*math.Cos(f[0]-2*f[3]))+
		float64(0.0078*math.Cos(2*f[3]))+float64(0.0028*math.Cos(2*f[0])))*deg)
	sinl, cosl = math.Sincos(lm * deg)
	sinp, cosp := math.Sincos(pm * deg)
	moon = [3]float64{rm * cosp * cosl, rm * (float64(cose*cosp*sinl) - float64(sine*sinp)), rm * (float64(sine*cosp*sinl) + float64(cose*sinp))}
	return sun, moon
}
