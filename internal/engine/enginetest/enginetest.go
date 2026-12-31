// Package enginetest は、測位の試験に使う衛星と観測を作る。
package enginetest

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// T0 は、暦の基準時刻。
var T0 = gtime.Date(2026, 8, 5, 0, 0, 0)

// Iono は、放送の電離層モデルの係数。
var Iono = [8]float64{1.1e-8, 1.5e-8, -6e-8, -1.2e-7, 9e4, 1.3e5, -6.5e4, -3.2e5}

// Constellation は、GPS 24機と Galileo 24機の暦を返す。
func Constellation() *navstore.Broadcast {
	b := new(navstore.Broadcast)
	b.Params.Iono.GPS = Iono
	_, toes := T0.GPS()
	for _, c := range []struct {
		sys  gnss.System
		a, i float64
		code int
	}{{gnss.GPS, 26560e3, 0.96, 0}, {gnss.Galileo, 29600e3, 0.977, navstore.GalileoINAV}} {
		for n := range 24 {
			b.Eph = append(b.Eph, navstore.Ephemeris{
				Sat: gnss.NewSat(c.sys, n+1), Type: 0, IODE: 10, IODC: 10, Code: c.code, Week: 2430,
				Toe: T0, Toc: T0, Ttr: T0.Add(-float64(n)), Toes: toes, Fit: 4,
				A: c.a, E: 0.002, I0: c.i, OMG0: float64(n/4) * math.Pi / 3, Omega: 0.5,
				M0: float64(n%4)*math.Pi/2 + float64(n/4)*0.26,
				F0: 1e-5 * float64(n-10), F1: 1e-12 * float64(n), TGD: [6]float64{-5e-9, -6e-9},
			})
		}
	}
	return b
}

// Observe は、位置 r で速度 v の受信機の、受信機時刻 t の観測を作る。clock は時計のずれ(m)、
// isb は Galileo の時計の差(m)。
func Observe(b *navstore.Broadcast, r coord.ECEF, v [3]float64, t gtime.Time, clock, isb float64) []gnss.Observation {
	nav := navstore.New()
	nav.PutBroadcast(b)
	pos := r.Geodetic()
	code := gnss.ParseCode("1C")
	var out []gnss.Observation
	at := t.Add(-clock / coord.C)
	for i := range b.Eph {
		s := b.Eph[i].Sat
		tau := 0.075
		var st ephem.State
		var dist float64
		var los coord.ECEF
		for range 5 { // 信号が届くまでの時間を決める
			st, _ = ephem.At(at.Add(-tau), at, s, nav, &ephem.Options{})
			dist, los, _ = coord.Range(st.Pos, r)
			tau = dist / coord.C
		}
		dir := pos.AzEl(los)
		if dir.El < 5*coord.Deg {
			continue
		}
		o := gnss.Observation{Time: t, Sat: s, Rcv: gnss.Rover}
		delay := model.Klobuchar(t, &b.Params.Iono.GPS, pos, dir) + model.Saastamoinen(pos, dir, 0.7)
		tgd, offset := b.Eph[i].TGD[0], 0.0
		if s.System() == gnss.Galileo {
			tgd, offset = b.Eph[i].TGD[1], isb
		}
		var rate float64
		for k := range los {
			rate += los[k] * (st.Vel[k] - v[k])
		}
		rate += coord.EarthRate / coord.C * (st.Vel[1]*r[0] + st.Pos[1]*v[0] - st.Vel[0]*r[1] - st.Pos[0]*v[1])
		o.Signal[0] = gnss.Signal{Code: code, SNR: 45000, Phase: 1,
			Range:   dist + clock + offset - coord.C*st.Clock + delay + coord.C*tgd,
			Doppler: float32(-(rate - coord.C*st.ClockRate) * gnss.FreqL1 / coord.C)}
		out = append(out, o)
	}
	return out
}
