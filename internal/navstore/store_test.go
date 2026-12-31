package navstore

import (
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

var t0 = gtime.Date(2026, 8, 5, 0, 0, 0)

func sat(id string) gnss.Sat { s, _ := gnss.ParseSat(id); return s }

func TestEphemerisSelection(t *testing.T) {
	s := New()
	g, e, c := sat("G01"), sat("E01"), sat("C20")
	for i, h := range []float64{0, 2, 4} {
		s.PutEphemeris(&Ephemeris{Sat: g, IODE: 10 + i, Toe: t0.Add(h * 3600), TGD: [6]float64{float64(i + 1)}})
		s.PutEphemeris(&Ephemeris{Sat: e, IODE: i, Toe: t0.Add(h * 3600), Code: GalileoINAV})
		s.PutEphemeris(&Ephemeris{Sat: c, IODE: 1, Toe: t0.Add(h * 3600), Toes: 259200 + h*3600})
	}
	s.PutEphemeris(&Ephemeris{Sat: e, IODE: 9, Toe: t0.Add(4.5 * 3600)}) // F/NAV

	iode := func(id gnss.Sat, h float64, want int) int {
		if x, ok := s.Ephemeris(id, t0.Add(h*3600), want); ok {
			return x.IODE
		}
		return -1
	}
	for _, x := range []struct {
		sat        gnss.Sat
		h          float64
		iode, want int
	}{
		{g, 0.9, -1, 10}, {g, 1, -1, 11} /* 同じ差なら後 */, {g, 3.5, -1, 12}, {g, 6.5, -1, -1},
		{g, 1, 10, 10}, {g, 1, 13, -1}, {g, 3, 10, -1},
		{e, 3.9, -1, 1} /* 未来の暦は使わない */, {e, 5, -1, 2}, {e, 0, -1, -1},
	} {
		if got := iode(x.sat, x.h, x.iode); got != x.want {
			t.Errorf("%v %g時 iode=%d: %d、正解は %d", x.sat, x.h, x.iode, got, x.want)
		}
	}
	toes := 259200 + 7200
	for _, n := range []int{toes % 8192, toes % 2048 / 8} { // MADOCA-PPP は8ビット、RTCM3 は10ビット
		if x, ok := s.Ephemeris(c, t0, n); !ok || int(x.Toes) != toes {
			t.Errorf("BeiDou の番号 %d: %+v", n, x)
		}
	}
	if s.GroupDelay(g)[0] != 1 || s.GroupDelay(sat("G02")) != [6]float64{} {
		t.Error("群遅延")
	}
}

func TestGLONASSChannel(t *testing.T) {
	s := New()
	s.PutBroadcast(&Broadcast{GLO: []GLOEphemeris{{Sat: sat("R01"), FCN: -4, DTauN: 2}}})
	s.params.GLOChannel[1] = 8 + 3
	for id, want := range map[string]int{"R01": -4, "R02": 3} {
		if n, ok := s.GLOChannel(sat(id)); !ok || n != want {
			t.Errorf("%s: %d %v", id, n, ok)
		}
	}
	for _, id := range []string{"R03", "G01"} {
		if _, ok := s.GLOChannel(sat(id)); ok {
			t.Errorf("%s: チャンネルがあります", id)
		}
	}
	if s.GroupDelay(sat("R01"))[0] != -2 {
		t.Error("群遅延")
	}
}

func TestSnapshot(t *testing.T) {
	s := New()
	g := sat("G01")
	s.PutEphemeris(&Ephemeris{Sat: g, IODE: 1, Toe: t0})
	c := &SSR{URA: 1}
	c.Time[SSROrbit] = t0
	if !s.PutSSR(Main, g, c, t0) || s.PutSSR(Main, g, c, t0.Add(-1)) {
		t.Error("先の補正の扱い")
	}
	c.URA = 2 // 渡した後の書き換えは影響しない
	s.PutRegion(&Region{ID: 5})
	s.PutRegion(&Region{ID: 2})
	old := s.Snapshot()
	s.PutEphemeris(&Ephemeris{Sat: g, IODE: 2, Toe: t0})
	s.PutRegion(&Region{ID: 5, Alert: true})
	c.IOD[SSROrbit] = 1
	if s.PutSSR(Main, g, c, t0) {
		t.Error("IOD のそろわない補正を保管しています")
	}
	c.IOD[SSRClock] = 1
	s.PutSSR(Main, g, c, t0)

	if e, _ := old.Ephemeris(g, t0, -1); e.IODE != 1 || old.SSR(Main, g).URA != 1 || old.Regions()[1].Alert {
		t.Error("写しが変わっています")
	}
	if e, _ := s.Ephemeris(g, t0, -1); e.IODE != 2 || s.SSR(Main, g).URA != 2 || !s.Regions()[1].Alert || s.Regions()[0].ID != 2 {
		t.Error("新しい値がありません")
	}
	if s.SSR(Substitute, g) != nil {
		t.Error("別の使いみちの補正")
	}
}

func TestPreciseSort(t *testing.T) {
	a, b, c := PreciseClock{Time: t0.Add(30)}, PreciseClock{Time: t0}, PreciseClock{Time: t0}
	b.Bias[1], b.Bias[2], c.Bias[2] = 1, 2, 3
	p := Precise{Clocks: []PreciseClock{a, b, c}}
	p.Sort()
	if len(p.Clocks) != 2 || p.Clocks[0].Bias[1] != 1 || p.Clocks[0].Bias[2] != 3 || p.Clocks[1].Time != a.Time {
		t.Errorf("%d 時刻、%v", len(p.Clocks), p.Clocks[0].Bias[:3])
	}
}

func TestBroadcastSpan(t *testing.T) {
	toe := gtime.Date(2026, 8, 5, 12, 0, 0)
	var b Broadcast
	if _, _, ok := b.Span(gnss.GPS | gnss.Galileo); ok {
		t.Error("空の暦に期間があります")
	}
	b.Eph = []Ephemeris{{Sat: gnss.NewSat(gnss.Galileo, 1), Toe: toe}, {Sat: gnss.NewSat(gnss.GPS, 1), Toe: toe.Add(3600)}, {Sat: gnss.NewSat(gnss.GPS, 2)}}
	b.GLO = []GLOEphemeris{{Sat: gnss.NewSat(gnss.GLONASS, 1), Toe: toe.Add(-3600)}}
	for _, c := range []struct {
		sys         gnss.System
		first, last float64
	}{{gnss.GPS, 3600 - 7201, 3600 + 7201}, {gnss.Galileo, 0, 14400}, {gnss.GPS | gnss.Galileo | gnss.GLONASS, -5400, 14400}} {
		first, last, ok := b.Span(c.sys)
		if !ok || first.Sub(toe) != c.first || last.Sub(toe) != c.last {
			t.Errorf("%v: %v - %v、%v", c.sys, first.Format(0), last.Format(0), ok)
		}
	}
	if _, _, ok := b.Span(gnss.BeiDou); ok {
		t.Error("無い系に期間があります")
	}
}
