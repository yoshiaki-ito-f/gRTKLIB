package model

import (
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

func at(t golden.Time) gtime.Time { return gtime.Time{Sec: t.Time, Frac: float64(t.Sec)} }
func geo(p golden.Fs) coord.Geodetic {
	return coord.Geodetic{Lat: float64(p[0]), Lon: float64(p[1]), H: float64(p[2])}
}
func dir(a golden.Fs) coord.AzEl { return coord.AzEl{Az: float64(a[0]), El: float64(a[1])} }

func TestGolden(t *testing.T) {
	t.Run("sunmoonpos", func(t *testing.T) {
		golden.Each(t, "sunmoonpos", func(t *testing.T, in struct {
			Tutc golden.Time
			Erpv golden.Fs
		}, out struct {
			Rsun, Rmoon golden.Fs
			GMST        golden.F
		}) {
			if in.Tutc.Time == 0 {
				return // MALIB の eci2ecef が時刻 0 で誤る(coord の試験を参照)
			}
			sun, moon, gmst := SunMoon(at(in.Tutc), coord.ERP{XP: float64(in.Erpv[0]), YP: float64(in.Erpv[1]),
				UT1UTC: float64(in.Erpv[2]), LOD: float64(in.Erpv[3])})
			golden.Near(t, "sun", sun[:], out.Rsun.Slice(), 0, 0.5)
			golden.Near(t, "moon", moon[:], out.Rmoon.Slice(), 0, 1e-3)
			golden.Near(t, "gmst", []float64{gmst}, []float64{float64(out.GMST)}, 0, 1e-12)
		})
	})
	t.Run("tropmodel", func(t *testing.T) {
		golden.Each(t, "tropmodel", func(t *testing.T, in struct {
			Pos, Azel golden.Fs
			Humi      golden.F
		}, out struct{ Trop golden.F }) {
			golden.Near(t, "trop", []float64{Saastamoinen(geo(in.Pos), dir(in.Azel), float64(in.Humi))}, []float64{float64(out.Trop)}, 1e-12, 0)
		})
	})
	t.Run("tropmapf", func(t *testing.T) {
		golden.Each(t, "tropmapf", func(t *testing.T, in struct {
			Time      golden.Time
			Pos, Azel golden.Fs
		}, out struct{ Mapfd, Mapfw golden.F }) {
			d, w := TroposphereMapping(at(in.Time), geo(in.Pos), dir(in.Azel))
			golden.Near(t, "mapf", []float64{d, w}, []float64{float64(out.Mapfd), float64(out.Mapfw)}, 1e-12, 0)
		})
	})
	t.Run("ionmodel", func(t *testing.T) {
		golden.Each(t, "ionmodel", func(t *testing.T, in struct {
			T              golden.Time
			Ion, Pos, Azel golden.Fs
		}, out struct{ Ion golden.F }) {
			c := [8]float64(in.Ion.Slice())
			golden.Near(t, "ion", []float64{Klobuchar(at(in.T), &c, geo(in.Pos), dir(in.Azel))}, []float64{float64(out.Ion)}, 1e-12, 0)
		})
	})
	t.Run("ionmapf", func(t *testing.T) {
		golden.Each(t, "ionmapf", func(t *testing.T, in struct{ Pos, Azel golden.Fs }, out struct{ Mapf golden.F }) {
			golden.Near(t, "mapf", []float64{IonosphereMapping(geo(in.Pos), dir(in.Azel))}, []float64{float64(out.Mapf)}, 1e-12, 0)
		})
	})
}
