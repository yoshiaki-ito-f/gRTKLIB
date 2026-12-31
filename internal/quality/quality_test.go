package quality

import (
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

func TestMask(t *testing.T) {
	const text = `# 緯度, 経度, 高さ, 種類, 向き, 刻み, 仰角
38.25, 140.84, 150, S, H, 90, 10, 30, 0, 0
38.25, 140.84, 150, T, Z, 180, 80, 90
38.25, 140.84, 150, V, H, 360, 60
38.25, 140.84, 150, S, H, 0, 60
38.25, 140.84, 150, Q, H, 90, 60
38.25, 140.84
`
	m, err := ReadMask(strings.NewReader(text), "ST")
	if err != nil {
		t.Fatal(err)
	}
	at := func(lat float64) coord.ECEF {
		return coord.Geodetic{Lat: lat * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}.ECEF()
	}
	near, far := at(38.25001), at(38.2502) // 約1 m と約22 m
	for _, c := range []struct {
		pos    coord.ECEF
		az, el float64
		want   bool
	}{
		{near, 0, 9, true}, {near, 0, 11, false},
		{near, 45, 19, true}, {near, 45, 21, false}, // 10度と30度の間
		{near, 135, 14, true}, {near, 135, 16, false},
		{near, 200, 1, false},
		{near, -45, 1, true}, // 315度。0度と10度の間
		{near, 0, 81, true},  // 天頂側
		{near, 90, 84, false}, {near, 90, 86, true},
		{near, 0, 50, false}, // 種類 V は使わない
		{far, 0, 5, false},
	} {
		if got := m.Masked(c.pos, coord.AzEl{Az: c.az * coord.Deg, El: c.el * coord.Deg}); got != c.want {
			t.Errorf("方位 %g 仰角 %g: %v", c.az, c.el, got)
		}
	}
	if (*Mask)(nil).Masked(near, coord.AzEl{}) {
		t.Error("マスクなしで隠れています")
	}
}

func TestExclusions(t *testing.T) {
	const text = `# 始まり, 終わり, 衛星
2026/08/05 01:00:00, 2026/08/05 02:00:00, G01, E07 # 注
2026/08/05 03:00:00, , J02
, 2026/08/05 00:30:00, C20
, , G02
bad
`
	e, err := ReadExclusions(strings.NewReader(text))
	if err != nil {
		t.Fatal(err)
	}
	for _, c := range []struct {
		sat    string
		minute float64
		want   bool
	}{
		{"G01", 59, false}, {"G01", 60, true}, {"E07", 120, true}, {"G01", 121, false},
		{"J02", 179, false}, {"J02", 9999, true}, {"C20", -9999, true}, {"C20", 31, false},
		{"G02", 60, false}, {"G03", 60, false},
	} {
		s, err := gnss.ParseSat(c.sat)
		if err != nil {
			t.Fatal(err)
		}
		if got := e.Excluded(gtime.Date(2026, 8, 5, 0, 0, 0).Add(c.minute*60), s); got != c.want {
			t.Errorf("%s %g 分: %v", c.sat, c.minute, got)
		}
	}
	if (*Exclusions)(nil).Excluded(gtime.Time{}, 1) {
		t.Error("指定なしで除外しています")
	}
}

func FuzzRead(f *testing.F) {
	f.Add("38.25, 140.84, 150, S, H, 90, 10, 30\n")
	f.Add("2026/08/05 01:00:00, , G01\n")
	f.Fuzz(func(t *testing.T, s string) {
		if m, err := ReadMask(strings.NewReader(s), "STVX"); err == nil {
			for _, p := range m.points {
				for az := -400.0; az < 800; az += 97 {
					m.Masked(p.pos, coord.AzEl{Az: az * coord.Deg, El: 0.3})
				}
			}
		}
		if e, err := ReadExclusions(strings.NewReader(s)); err == nil {
			e.Excluded(gtime.Date(2026, 8, 5, 0, 0, 0), 1)
		}
	})
}
