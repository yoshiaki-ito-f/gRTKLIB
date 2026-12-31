package gtime

import (
	"math"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
)

type (
	gt  = golden.Time
	inT struct{ T gt }
	ouT struct{ T gt }
	wk  struct {
		Week int
		Sec  golden.F
	}
)

func tm(g gt) Time { return Time{g.Time, float64(g.Sec)} }

func TestConvertGolden(t *testing.T) {
	for name, f := range map[string]func(Time) Time{
		"gpst2bdt": GPSToBDT, "bdt2gpst": BDTToGPS, "gpst2utc": GPSToUTC, "utc2gpst": UTCToGPS,
	} {
		t.Run(name, func(t *testing.T) {
			golden.Each(t, name, func(t *testing.T, in inT, out ouT) {
				if g := f(tm(in.T)); g != tm(out.T) {
					t.Errorf("%v: %v、正解は %v", tm(in.T), g, tm(out.T))
				}
			})
		})
	}
	for name, f := range map[string]func(int, float64) Time{
		"gpst2time": FromGPS, "gst2time": FromGalileo, "bdt2time": FromBeiDou,
	} {
		t.Run(name, func(t *testing.T) {
			golden.Each(t, name, func(t *testing.T, in wk, out ouT) {
				if g := f(in.Week, float64(in.Sec)); g != tm(out.T) {
					t.Errorf("%v: %v、正解は %v", in, g, tm(out.T))
				}
			})
		})
	}
	for name, f := range map[string]func(Time) (int, float64){
		"time2gpst": Time.GPS, "time2gst": Time.Galileo, "time2bdt": Time.BeiDou,
	} {
		t.Run(name, func(t *testing.T) {
			golden.Each(t, name, func(t *testing.T, in inT, out wk) {
				if w, s := f(tm(in.T)); w != out.Week || s != float64(out.Sec) {
					t.Errorf("%v: %d %v、正解は %v", tm(in.T), w, s, out)
				}
			})
		})
	}
}

func TestCalendarGolden(t *testing.T) {
	golden.Each(t, "epoch2time", func(t *testing.T, in struct{ Ep golden.Fs }, out ouT) {
		e := in.Ep
		if g := Date(int(e[0]), int(e[1]), int(e[2]), int(e[3]), int(e[4]), float64(e[5])); g != tm(out.T) {
			t.Errorf("%v: %v、正解は %v", e, g, tm(out.T))
		}
	})
	golden.Each(t, "time2epoch", func(t *testing.T, in inT, out struct{ Ep golden.Fs }) {
		c := tm(in.T).Calendar()
		golden.Same(t, "ep", []float64{float64(c.Year), float64(c.Month), float64(c.Day), float64(c.Hour), float64(c.Min), c.Sec}, out.Ep.Slice())
	})
	golden.Each(t, "time2doy", func(t *testing.T, in inT, out struct{ Doy golden.F }) {
		if g := tm(in.T).DayOfYear(); g != float64(out.Doy) {
			t.Errorf("%v、正解は %v", g, out.Doy)
		}
	})
}

func TestArithmeticGolden(t *testing.T) {
	golden.Each(t, "timeadd", func(t *testing.T, in struct {
		T   gt
		Sec golden.F
	}, out ouT) {
		if g := tm(in.T).Add(float64(in.Sec)); g != tm(out.T) {
			t.Errorf("%v: %v、正解は %v", in, g, tm(out.T))
		}
	})
	golden.Each(t, "timediff", func(t *testing.T, in struct{ T1, T2 gt }, out struct{ Diff golden.F }) {
		if g := tm(in.T1).Sub(tm(in.T2)); g != float64(out.Diff) {
			t.Errorf("%v、正解は %v", g, out.Diff)
		}
	})
}

func TestFormatGolden(t *testing.T) {
	golden.Each(t, "time2str", func(t *testing.T, in struct {
		T gt
		N int
	}, out struct{ S string }) {
		if g := tm(in.T).Format(in.N); g != out.S {
			t.Errorf("%v 桁数 %d: %q、正解は %q", tm(in.T), in.N, g, out.S)
		}
	})
	golden.Each(t, "str2time", func(t *testing.T, in struct {
		S    string
		I, N int
	}, out struct {
		Stat int
		T    gt
	}) {
		s := in.S[min(in.I, len(in.S)):]
		g, err := ParseCalendar(s[:min(in.N, len(s))])
		if (err != nil) != (out.Stat != 0) || (err == nil && g != tm(out.T)) {
			t.Errorf("%q: %v %v、正解は %v", s, g, err, out)
		}
	})
}

func TestGMSTGolden(t *testing.T) {
	golden.Each(t, "utc2gmst", func(t *testing.T, in struct {
		T   gt
		UT1 golden.F `json:"ut1_utc"`
	}, out struct{ GMST golden.F }) {
		golden.Same(t, "gmst", []float64{GMST(tm(in.T), float64(in.UT1))}, []float64{float64(out.GMST)})
	})
}

func TestAdjustGPSWeek(t *testing.T) {
	now := FromGPS(2430, 0)
	for in, want := range map[int]int{0: 2048, 382: 2430, 383: 2431, 384: 1408, 2430: 2430} {
		if g := AdjustGPSWeek(in, now); g != want {
			t.Errorf("%d: %d、正解は %d", in, g, want)
		}
	}
}

func TestInSpan(t *testing.T) {
	ts := Date(2026, 8, 5, 0, 0, 0)
	te := ts.Add(3600)
	for _, c := range []struct {
		dt, step float64
		want     bool
	}{{0, 0, true}, {-1, 0, false}, {3600, 0, true}, {3601, 0, false}, {30, 30, true}, {31, 30, false}} {
		if g := InSpan(ts.Add(c.dt), ts, te, c.step); g != c.want {
			t.Errorf("%+v: %v", c, g)
		}
	}
	if !InSpan(ts, Time{}, Time{}, 0) {
		t.Error("制限なしで除かれています")
	}
}

func TestFromStd(t *testing.T) {
	u := FromStd(time.Date(2026, 8, 5, 1, 2, 3, 500e6, time.FixedZone("JST", 9*3600)))
	if s := u.Format(1); s != "2026/08/04 16:02:03.5" {
		t.Error(s)
	}
	if w, tow := FromGPS(2430, 604799.5).GPS(); w != 2430 || math.Abs(tow-604799.5) > 1e-9 {
		t.Error(w, tow)
	}
}

func FuzzParseCalendar(f *testing.F) {
	f.Add("2026 8 5 1 2 3")
	f.Add("99 1 2 3 4 5.5")
	f.Fuzz(func(t *testing.T, s string) { ParseCalendar(s) })
}
