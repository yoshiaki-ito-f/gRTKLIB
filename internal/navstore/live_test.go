package navstore

import (
	"bytes"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

func TestLive(t *testing.T) {
	sat := func(s string) gnss.Sat {
		v, err := gnss.ParseSat(s)
		if err != nil {
			t.Fatal(err)
		}
		return v
	}
	t0 := gtime.Date(2026, 8, 5, 0, 0, 0)
	eph := func(s string, iode int, dt float64, set int) *Ephemeris {
		code := 0
		if s[0] == 'E' {
			code = GalileoINAV
			if set == 1 {
				code = GalileoFNAV
			}
		}
		return &Ephemeris{Sat: sat(s), IODE: iode, Toe: t0.Add(dt), Toc: t0.Add(dt), Type: set, Code: code, TGD: [6]float64{float64(iode)}}
	}
	l := NewLive()
	iodes := func(v *Store, s string) (r []int) {
		for _, e := range v.eph[sat(s)] {
			r = append(r, e.IODE)
		}
		return r
	}
	check := func(v *Store, s string, want ...int) {
		t.Helper()
		got := iodes(v, s)
		if len(got) != len(want) {
			t.Fatalf("%s: %v、正しくは %v", s, got, want)
		}
		for i := range got {
			if got[i] != want[i] {
				t.Fatalf("%s: %v、正しくは %v", s, got, want)
			}
		}
	}
	l.PutEphemeris(eph("G01", 1, 0, 0))
	l.PutEphemeris(eph("G01", 1, 0, 0)) // 同じものは捨てる
	check(&l.Store, "G01", 1)
	l.PutEphemeris(eph("G01", 2, 7200, 0))
	before := l.Snapshot()
	l.PutEphemeris(eph("G01", 1, 0, 0)) // 前のものと同じ
	check(&l.Store, "G01", 2, 1)
	l.PutEphemeris(eph("G01", 3, 14400, 0))
	check(&l.Store, "G01", 3, 2)
	check(before, "G01", 2, 1) // 写しは変わらない
	l.PutEphemeris(eph("E01", 5, 0, 0))
	l.PutEphemeris(eph("E01", 6, 0, 1))
	l.PutEphemeris(eph("E01", 7, 600, 0))
	check(&l.Store, "E01", 7, 6, 5)
	l.Restart()
	l.PutEphemeris(eph("G01", 3, 14400, 0)) // 前の測位のものは必ず差し替える
	check(&l.Store, "G01", 3, 3)

	for _, c := range []struct {
		sat         string
		iode        int
		orbit, clk  int
		taken, used bool
	}{
		{"G01", 3, 1, 1, true, true},
		{"G01", 3, 1, 2, false, false},
		{"G01", 9, 1, 1, true, false},
		{"E01", 5, 1, 1, true, true},
		{"E01", 6, 1, 1, true, false}, // F/NAV には合わせない
		{"C01", 9, 1, 1, true, true},
		{"R01", 9, 1, 1, true, false},
	} {
		s := sat(c.sat)
		l.ssr[Main][s] = nil
		taken := l.PutSSR(Main, s, &SSR{IODE: c.iode, IOD: [numSSRParts]int{c.orbit, c.clk}})
		if taken != c.taken || (l.SSR(Main, s) != nil) != c.used {
			t.Errorf("%+v: %v %v", c, taken, l.SSR(Main, s))
		}
	}

	for i := range 3 {
		l.PutGLOEphemeris(&GLOEphemeris{Sat: sat("R02"), IODE: i, FCN: -7 + i, Toe: t0.Add(float64(i) * 900), Tof: t0, TauN: 1e-5})
		l.PutSBASEphemeris(&SBASEphemeris{Sat: sat("S20"), T0: t0.Add(float64(i) * 64)})
	}
	if g, s := l.Store.glo[sat("R02")], l.sbas[sat("S20")]; len(g) != 2 || g[0].IODE != 2 || len(s) != 2 || s[0].T0.Sub(t0) != 128 {
		t.Errorf("%v %v", g, s)
	}
	l.params.Iono.GPS[0], l.params.UTC.GPS[4] = 1.5e-8, 18
	var b bytes.Buffer
	if err := l.Save(&b); err != nil {
		t.Fatal(err)
	}
	if !strings.Contains(b.String(), "\nR02,2,-5,0,0,0,") || !strings.HasSuffix(b.String(), ",18") {
		t.Error(b.String())
	}
	m := NewLive()
	if err := m.Load(strings.NewReader("G05,1,2\nX,1\nG06," + strings.Repeat("nan,", 40) + "\n" + b.String())); err != nil {
		t.Fatal(err)
	}
	var c bytes.Buffer
	if err := m.Save(&c); err != nil || c.String() != b.String() {
		t.Errorf("読んで書くと変わります: %v\n%s\n%s", err, b.String(), c.String())
	}
}
