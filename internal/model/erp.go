package model

import (
	"bufio"
	"io"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// earthRotation は、1つの時刻の地球回転パラメータ。
type earthRotation struct {
	mjd    float64
	erp    coord.ERP
	xr, yr float64 // 極運動の変化(rad/日)
}

// EarthRotation は、IGS の ERP 形式のファイルの値。
type EarthRotation struct {
	data []earthRotation
}

// Read は、ERP 形式のファイルを読んで加える。
func (e *EarthRotation) Read(r io.Reader) error {
	const microArcSec = 1e-6 * coord.Deg / 3600
	sc := bufio.NewScanner(r)
	for sc.Scan() {
		var v [14]float64
		if column.Floats(sc.Bytes(), v[:]) < 5 {
			continue
		}
		e.data = append(e.data, earthRotation{
			mjd: v[0],
			erp: coord.ERP{XP: v[1] * microArcSec, YP: v[2] * microArcSec, UT1UTC: v[3] * 1e-7, LOD: v[4] * 1e-7},
			xr:  v[12] * microArcSec, yr: v[13] * microArcSec,
		})
	}
	slices.SortStableFunc(e.data, func(a, b earthRotation) int {
		switch {
		case a.mjd < b.mjd:
			return -1
		case a.mjd > b.mjd:
			return 1
		}
		return 0
	})
	return sc.Err()
}

func mjdOf(t gtime.Time) float64 {
	return 51544.5 + gtime.GPSToUTC(t).Sub(gtime.Date(2000, 1, 1, 12, 0, 0))/86400
}

// Span は、最初と最後の値の時刻を返す。
func (e *EarthRotation) Span() (first, last gtime.Time, ok bool) {
	if len(e.data) == 0 {
		return first, last, false
	}
	at := func(mjd float64) gtime.Time {
		return gtime.UTCToGPS(gtime.Date(2000, 1, 1, 12, 0, 0).Add((mjd - 51544.5) * 86400))
	}
	return at(e.data[0].mjd), at(e.data[len(e.data)-1].mjd), true
}

// At は、時刻 t の値を返す。範囲の外では端の値から外挿し、値が無ければ 0 を返す。
func (e *EarthRotation) At(t gtime.Time) coord.ERP {
	n := len(e.data)
	if n == 0 {
		return coord.ERP{}
	}
	mjd := mjdOf(t)
	for _, d := range [...]*earthRotation{&e.data[0], &e.data[n-1]} {
		if day := mjd - d.mjd; (d == &e.data[0] && day <= 0) || (d == &e.data[n-1] && day >= 0) {
			p := d.erp
			p.XP += float64(d.xr * day)
			p.YP += float64(d.yr * day)
			p.UT1UTC -= float64(p.LOD * day)
			return p
		}
	}
	i := max(slices.IndexFunc(e.data, func(d earthRotation) bool { return mjd < d.mjd }), 1)
	p, q := &e.data[i-1], &e.data[i]
	a := (mjd - p.mjd) / (q.mjd - p.mjd)
	mix := func(x, y float64) float64 { return float64((1-a)*x) + float64(a*y) }
	return coord.ERP{
		XP: mix(p.erp.XP, q.erp.XP), YP: mix(p.erp.YP, q.erp.YP),
		UT1UTC: mix(p.erp.UT1UTC, q.erp.UT1UTC), LOD: mix(p.erp.LOD, q.erp.LOD),
	}
}
