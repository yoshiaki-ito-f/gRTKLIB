package ephem

import (
	"fmt"
	"math"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rinex"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// navFile は、値を丸めて作った試験用の放送暦。
const navFile = `     3.04           N: GNSS NAV DATA    M: MIXED            RINEX VERSION / TYPE
                                                            END OF HEADER
G01 2026 08 05 00 00 00 2.049100000000E-04-9.436000000000E-12 0.000000000000E+00
     1.720000000000E+02-4.196900000000E+01 4.388000000000E-09-2.694900000000E+00
    -2.168100000000E-06 1.844500000000E-03 6.340400000000E-06 5.153600000000E+03
     2.592000000000E+05-1.862600000000E-08 3.781500000000E-01 7.450600000000E-09
     9.570900000000E-01 2.550000000000E+02 1.754000000000E-01-8.154300000000E-09
    -1.903700000000E-10 1.000000000000E+00 2.430000000000E+03 0.000000000000E+00
     2.000000000000E+00 0.000000000000E+00-8.847600000000E-09 9.400000000000E+02
     2.520180000000E+05 4.000000000000E+00
C01 2026 08 05 00 00 00-8.866200000000E-07-3.730300000000E-14 0.000000000000E+00
     1.000000000000E+00-4.457700000000E+02 6.075600000000E-09-1.482700000000E+00
    -1.447400000000E-05 5.134100000000E-04-8.465700000000E-06 6.493400000000E+03
     2.592000000000E+05-1.587900000000E-07 3.140400000000E+00-1.927800000000E-07
     8.088700000000E-02 2.531900000000E+02 8.377300000000E-01-5.032000000000E-09
     1.639400000000E-10 0.000000000000E+00 1.074000000000E+03 0.000000000000E+00
     2.000000000000E+00 0.000000000000E+00 4.500000000000E-09 4.500000000000E-09
     2.592000000000E+05 1.000000000000E+00
C20 2026 08 05 00 00 00-8.855700000000E-04 2.766700000000E-12 0.000000000000E+00
     1.000000000000E+00 6.171900000000E+00 3.359100000000E-09 4.157300000000E-01
     2.356200000000E-07 7.849500000000E-04 7.622900000000E-06 5.282600000000E+03
     2.592000000000E+05-1.862600000000E-09 1.936200000000E+00 8.288800000000E-08
     9.899800000000E-01 2.246700000000E+02 3.459700000000E-01-6.600300000000E-09
     5.278800000000E-10 0.000000000000E+00 1.074000000000E+03 0.000000000000E+00
     2.000000000000E+00 0.000000000000E+00 1.190000000000E-08 1.190000000000E-08
     2.592000000000E+05 1.000000000000E+00
E02 2026 08 05 00 00 00 5.951700000000E-05 2.728500000000E-12 0.000000000000E+00
     5.100000000000E+01 1.038400000000E+02 3.125100000000E-09-6.653000000000E-01
     4.826100000000E-06 2.703000000000E-04 9.266700000000E-06 5.440600000000E+03
     2.592000000000E+05-1.862600000000E-08-1.573800000000E+00-7.450600000000E-09
     9.609400000000E-01 1.431900000000E+02-7.996800000000E-02-5.532400000000E-09
     1.107200000000E-11 5.170000000000E+02 2.430000000000E+03 0.000000000000E+00
     3.120000000000E+00 0.000000000000E+00-3.492500000000E-09 0.000000000000E+00
     2.599000000000E+05
R01 2026 08 05 00 15 00 1.800400000000E-04 9.094900000000E-13 2.592000000000E+05
     9.655700000000E+03-1.179700000000E+00 0.000000000000E+00 0.000000000000E+00
     4.834500000000E+03 2.936700000000E+00-0.000000000000E+00 1.000000000000E+00
    -2.311600000000E+04 1.226100000000E-01 1.862600000000E-09 0.000000000000E+00
S21 2026 08 05 00 03 44 0.000000000000E+00 0.000000000000E+00 2.594240000000E+05
     4.200468400000E+04 0.000000000000E+00 0.000000000000E+00 6.300000000000E+01
    -3.674932960000E+03 0.000000000000E+00 0.000000000000E+00 3.276700000000E+04
     0.000000000000E+00 0.000000000000E+00 0.000000000000E+00 4.100000000000E+01
`

var t0 = gtime.Date(2026, 8, 5, 0, 0, 0)

func store(t testing.TB) *navstore.Store {
	t.Helper()
	var d rinex.Data
	if _, err := d.Read(strings.NewReader(navFile), rinex.Options{}); err != nil {
		t.Fatal(err)
	}
	d.Nav.Sort()
	s := navstore.New()
	s.PutBroadcast(&d.Nav)
	return s
}

func sat(id string) gnss.Sat {
	s, err := gnss.ParseSat(id)
	if err != nil {
		panic(err)
	}
	return s
}

func dist(a, b [3]float64) float64 {
	return math.Hypot(math.Hypot(a[0]-b[0], a[1]-b[1]), a[2]-b[2])
}

// TestBroadcast は、同じファイルから MALIB の satpos が求めた値と比べる。
func TestBroadcast(t *testing.T) {
	nav := store(t)
	for _, c := range []struct {
		id       string
		dt       float64
		pos, vel [3]float64
		clk, v   float64
		health   int
	}{
		{"G01", 300, [3]float64{-17151177.3776, -15292300.3373, -13405005.6217}, [3]float64{1687.3479, 294.6578, -2488.2310}, 2.049091552232261e-04, 5.76, 0},
		{"G01", 1500, [3]float64{-14908512.5057, -14955477.7649, -16171844.3581}, [3]float64{2042.1915, 255.3114, -2111.4100}, 2.048984498424399e-04, 5.76, 0},
		{"R01", 300, [3]float64{10430666.2848, 3038771.5916, -23085809.6213}, [3]float64{-1325.7760, 2869.0682, -220.2343}, 1.800394379351800e-04, 25, 0},
		{"R01", 1500, [3]float64{9012140.3819, 6554488.1164, -22950849.5010}, [3]float64{-1030.2281, 2968.6792, 444.5377}, 1.800405293231800e-04, 25, 0},
		{"E02", 300, [3]float64{-12712864.2187, -21565066.2683, -15783239.7592}, [3]float64{-163.0877, -1575.6493, 2285.2341}, 5.951820255559329e-05, 8.762, 0},
		{"E02", 1500, [3]float64{-12970893.0137, -23274338.2894, -12876594.3431}, [3]float64{-257.4234, -1266.9338, 2550.2338}, 5.952139414345846e-05, 8.762, 0},
		{"C01", 300, [3]float64{-32284943.5762, 27115559.1161, 311670.5855}, [3]float64{0.9224, -1.2353, -7.3279}, -8.851582364542176e-07, 5.76, 0},
		{"C01", 1500, [3]float64{-32283945.8097, 27113964.0683, 301697.1378}, [3]float64{0.7395, -1.4217, -9.2840}, -8.852226473712389e-07, 5.76, 0},
		{"C20", 300, [3]float64{-16124229.8446, 15405970.4498, 16742297.8779}, [3]float64{524.4882, -1840.8542, 2201.1182}, -8.855700180058204e-04, 5.76, 0},
		{"C20", 1500, [3]float64{-15549633.3981, 13007233.4956, 19150911.3638}, [3]float64{422.6937, -2147.7854, 1804.3943}, -8.855669552557483e-04, 5.76, 0},
		{"S21", 300, [3]float64{42004684.0000, -3674932.9600, 0.0000}, [3]float64{0.0000, 0.0000, 0.0000}, 0.000000000000000e+00, 3.775e+07, 63},
	} {
		at := t0.Add(c.dt)
		st, ok := At(at, at, sat(c.id), nav, &Options{})
		if !ok || dist(st.Pos, c.pos) > 2e-4 || dist(st.Vel, c.vel) > 3e-4 || math.Abs(st.Clock-c.clk) > 1e-17 ||
			math.Abs(st.Var-c.v) > 1e-3*c.v || st.Health != c.health {
			t.Errorf("%s %+v %v、正解は %+v", c.id, st, ok, c)
		}
	}
	for id, dt := range map[string]float64{"G01": 7300, "G02": 0, "R01": 3000, "E02": -100, "C20": 21700, "S21": 700} {
		if at := t0.Add(dt); true {
			if _, ok := At(at, at, sat(id), nav, &Options{}); ok {
				t.Errorf("%s: 有効期間の外の暦を使っています", id)
			}
		}
	}
}

func TestSatellites(t *testing.T) {
	nav := store(t)
	o := []gnss.Observation{{Time: t0.Add(600), Sat: sat("G01")}, {Time: t0.Add(600), Sat: sat("G01")}, {Time: t0.Add(600), Sat: sat("G09")}}
	o[1].Signal[1].Range = 2.2e7 // 第1周波数が無くても使う
	o[2].Signal[0].Range = 2.2e7
	st := Satellites(nil, t0.Add(600), o, nav, &Options{})
	if len(st) != 3 || st[0] != (State{}) || st[2] != (State{}) {
		t.Fatalf("%+v", st)
	}
	clk := 2.0490e-4
	want, _ := At(t0.Add(600-2.2e7/coord.C-clk), t0.Add(600), sat("G01"), nav, &Options{})
	if dist(st[1].Pos, want.Pos) > 1e-3 || math.Abs(st[1].Clock-want.Clock) > 1e-14 {
		t.Errorf("%+v、正解は %+v", st[1], want)
	}
}

func ssr() *navstore.SSR {
	c := &navstore.SSR{IODE: 172, Vendor: navstore.VendorL6, URA: 9}
	for i := range c.Time {
		c.Time[i], c.IOD[i], c.Interval[i] = t0.Add(600), 1, 30
	}
	return c
}

func TestSSR(t *testing.T) {
	g01, at := sat("G01"), t0.Add(615)
	get := func(c *navstore.SSR, o Options) (State, bool) {
		nav := store(t)
		if !nav.PutSSR(navstore.Main, g01, c, at) {
			t.Fatal("PutSSR")
		}
		return At(at, at, g01, nav, &o)
	}
	apc := Options{Mode: config.EphSSRAPC}
	brd, _ := At(at, at, g01, store(t), &Options{})
	base, ok := get(ssr(), apc)
	if !ok || base.Pos != brd.Pos || math.Abs(base.Clock-brd.Clock) > 1e-10 { // 相対論の式が違うので、数 cm の差は残る
		t.Fatalf("補正 0 で放送暦と違います: %+v %+v", base, brd)
	}
	if std := (3*1.25 - 1) * 1e-3; math.Abs(base.Var-std*std) > 1e-12 {
		t.Errorf("分散 %g", base.Var)
	}

	// 時刻は基準(600+15秒)なので、変化率は効かない。
	c := ssr()
	c.Orbit, c.OrbitRate, c.Clock, c.HighRateClock = [3]float64{1, 2, -3}, [3]float64{5, 5, 5}, [3]float64{4, 5, 6}, 7
	st, ok := get(c, apc)
	var d [3]float64
	for i := range d {
		d[i] = st.Pos[i] - base.Pos[i]
	}
	r, v := base.Pos, base.Vel
	if !ok || math.Abs(math.Sqrt(14)-dist(d, [3]float64{})) > 1e-6 {
		t.Errorf("移動量 %v", d)
	}
	along := (d[0]*v[0] + d[1]*v[1] + d[2]*v[2]) / dist(v, [3]float64{})
	if math.Abs(along+2) > 1e-6 {
		t.Errorf("進行方向 %g、正解は -2", along)
	}
	if rad := (d[0]*r[0] + d[1]*r[1] + d[2]*r[2]) / dist(r, [3]float64{}); math.Abs(rad+1) > 0.1 {
		t.Errorf("動径方向 %g、正解は約 -1", rad)
	}
	if x := (st.Clock - base.Clock) * coord.C; math.Abs(x-4) > 1e-6 {
		t.Errorf("時計 %g m、高速の時計は15秒前なので使わず 4 m のはず", x)
	}
	c.Time[navstore.SSRHighRateClock] = at.Add(-5)
	if st, _ := get(c, apc); math.Abs((st.Clock-base.Clock)*coord.C-11) > 1e-6 {
		t.Error("高速の時計を加えていません")
	}

	for name, edit := range map[string]func(*navstore.SSR){
		"暦の番号":    func(c *navstore.SSR) { c.IODE = 1 },
		"古い軌道":    func(c *navstore.SSR) { c.Time[navstore.SSROrbit] = t0.Add(500) },
		"大きすぎる軌道": func(c *navstore.SSR) { c.Orbit[0] = 11 },
		"大きすぎる時計": func(c *navstore.SSR) { c.Clock[0] = 400 },
		"時計が無い":   func(c *navstore.SSR) { c.Time[navstore.SSRClock] = gtime.Time{} },
	} {
		c := ssr()
		edit(c)
		if _, ok := get(c, apc); ok {
			t.Errorf("%s: 使えない補正を使っています", name)
		}
	}

	// 重心基準の補正では、アンテナの位置を加える。
	var ants Antennas
	a := &model.Antenna{Type: "BLOCK IIIA", Sat: g01}
	a.Offset[0], a.Offset[1] = [3]float64{0, 0, 1.5}, [3]float64{0, 0, 1.5}
	ants[g01] = a
	st, ok = get(ssr(), Options{Mode: config.EphSSRCOM, Antennas: &ants})
	if h := dist(st.Pos, [3]float64{}) - dist(base.Pos, [3]float64{}); !ok || math.Abs(h+1.5) > 1e-6 {
		t.Errorf("地球の向きに %g m 動いています。正解は 1.5", -h)
	}
}

// sp3 は、円軌道の精密暦を作る。G02 は時計の値が無く、G03 は途中で軌道の値が無い。
func sp3(n int) string {
	var b strings.Builder
	b.WriteString("#dP2026  8  5  0  0  0.00000000      15 ORBIT IGS20 FIT  TST\n%c G  cc GPS ccc\n%f  1.2500000  1.025000000\n")
	for k := range n {
		p := circle(float64(k) * 900)
		fmt.Fprintf(&b, "*  2026  8  5 %2d %2d  0.00000000\n", k/4, k%4*15)
		fmt.Fprintf(&b, "PG01%14.6f%14.6f%14.6f%14.6f 10 10 10 100\n", p[0]/1e3, p[1]/1e3, p[2]/1e3, 100+float64(k))
		fmt.Fprintf(&b, "EP  12  12  12  45\nVG01%14.6f%14.6f%14.6f%14.6f\n", 1., 2., 3., 4.)
		fmt.Fprintf(&b, "P 2 %14.6f%14.6f%14.6f%14.6f\n", p[0]/1e3, p[1]/1e3, p[2]/1e3, 999999.999999)
		if k == 8 {
			p = [3]float64{}
		}
		fmt.Fprintf(&b, "PG03%14.6f%14.6f%14.6f%14.6f\n", p[0]/1e3, p[1]/1e3, p[2]/1e3, 0.)
	}
	b.WriteString("EOF\n")
	return b.String()
}

// circle は、慣性系の円軌道を ECEF で表した位置。
func circle(t float64) [3]float64 {
	s, c := math.Sincos(2 * math.Pi * t / 43080)
	x, y, z := 2.6e7*c, 2.6e7*s*math.Cos(0.96), 2.6e7*s*math.Sin(0.96)
	sg, cg := math.Sincos(coord.EarthRate * t)
	return [3]float64{cg*x + sg*y, -sg*x + cg*y, z}
}

func TestPrecise(t *testing.T) {
	p := new(navstore.Precise)
	if err := ReadSP3(strings.NewReader(sp3(20)), p); err != nil {
		t.Fatal(err)
	}
	p.Sort()
	if len(p.Orbits) != 20 {
		t.Fatalf("%d 時刻", len(p.Orbits))
	}
	nav := store(t)
	nav.PutPrecise(p)
	opt := &Options{Mode: config.EphPrecise}
	at := t0.Add(8100 + 300)
	st, ok := At(at, at, sat("G01"), nav, opt)
	if d := dist(st.Pos, circle(8400)); !ok || d > 0.01 {
		t.Errorf("補間の誤差 %g m", d)
	}
	rel := 2 * (st.Pos[0]*st.Vel[0] + st.Pos[1]*st.Vel[1] + st.Pos[2]*st.Vel[2]) / coord.C / coord.C
	if want := (109 + 1./3) * 1e-6; math.Abs(st.Clock+rel-want) > 1e-14 {
		t.Errorf("時計 %g、正解は %g", st.Clock+rel, want)
	}
	if want := (1e-6 + 1e-6) / (900 * 2); math.Abs(st.ClockRate-want) > 1e-13 {
		t.Errorf("時計の変化率 %g、正解は %g", st.ClockRate, want)
	}
	if st, ok := At(at, at, sat("G02"), nav, opt); !ok || st.Clock != 0 {
		t.Errorf("時計の無い衛星: %+v %v", st, ok)
	}
	// 時計が無ければ、放送暦の時計で代える。
	o := []gnss.Observation{{Time: at, Sat: sat("G02")}, {Time: at, Sat: sat("G01")}}
	o[0].Signal[0].Range, o[1].Signal[0].Range = 2.2e7, 2.2e7
	if s := Satellites(nil, at, o, nav, opt); s[0] != (State{}) {
		t.Errorf("放送暦も無い衛星 %+v", s[0])
	}
	if _, ok := At(at, at, sat("G03"), nav, opt); ok {
		t.Error("値の欠けた軌道を補間しています")
	}
	for _, dt := range []float64{-901, 19*900 + 901} {
		if at := t0.Add(dt); true {
			if _, ok := At(at, at, sat("G01"), nav, opt); ok {
				t.Errorf("%g 秒: 範囲の外を使っています", dt)
			}
		}
	}

	// 精密時計があれば、軌道のファイルの時計より優先する。
	c := navstore.PreciseClock{Time: t0.Add(8100)}
	d := navstore.PreciseClock{Time: t0.Add(8700)}
	c.Bias[sat("G01")], d.Bias[sat("G01")] = 1e-5, 3e-5
	p.Clocks = []navstore.PreciseClock{d, c}
	p.Sort()
	if st, ok := At(at, at, sat("G01"), nav, opt); !ok || math.Abs(st.Clock+rel-2e-5) > 1e-14 {
		t.Errorf("精密時計 %g", st.Clock+rel)
	}
}

func TestReadSP3Error(t *testing.T) {
	if err := ReadSP3(strings.NewReader("     3.04  OBSERVATION\n"), new(navstore.Precise)); err != ErrSP3 {
		t.Errorf("%v", err)
	}
}

func FuzzReadSP3(f *testing.F) {
	f.Add(sp3(2))
	f.Fuzz(func(_ *testing.T, s string) {
		p := new(navstore.Precise)
		_ = ReadSP3(strings.NewReader(s), p)
		p.Sort()
	})
}
