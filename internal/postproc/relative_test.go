package postproc

import (
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

func llh(g coord.Geodetic) string {
	return fmt.Sprintf("%.9f %.9f %.4f", coord.ToDeg(g.Lat), coord.ToDeg(g.Lon), g.H)
}

// TestRelative は、基準局の位置の与え方と処理の向きを変えて、DGPS の解を確かめる。
func TestRelative(t *testing.T) {
	files := map[string]string{"rover.obs": obsFile(0, 5), "a.nav": navFile(0), "other.pos": "35 135 0 OTHER\n", "sta.pos": "% 位置\n" + llh(site) + " test % 注釈\n"}
	files["base.obs"] = strings.Replace(files["rover.obs"], "RINEX VERSION / TYPE\n", fmt.Sprintf("RINEX VERSION / TYPE\n%-60sMARKER NAME\n", "TEST00JPN")+
		fmt.Sprintf("%14.4f%14.4f%14.4f%18sAPPROX POSITION XYZ\n", site.ECEF()[0], site.ECEF()[1], site.ECEF()[2], "")+
		fmt.Sprintf("%14.4f%14.4f%14.4f%18sANTENNA: DELTA H/E/N\n", 0.0, 0.0, 0.0, ""), 1)
	for name, x := range map[string]struct {
		set   func(*config.Config)
		lines int
	}{
		"座標":      {nil, 5},
		"単独測位の平均": {func(c *config.Config) { c.Antenna[1].PosType = config.PosSingle }, 5},
		"位置のファイル": {func(c *config.Config) { c.Antenna[1].PosType = config.PosFile }, 5},
		"ファイルに無い、単独測位で代用": {func(c *config.Config) {
			c.Antenna[1].PosType, c.Files.StaPos = config.PosFile, filepath.Join(filepath.Dir(c.Files.StaPos), "other.pos")
		}, 5},
		"見出しの位置": {func(c *config.Config) { c.Antenna[1].PosType = config.PosRINEX }, 5},
		"後ろ向き":   {func(c *config.Config) { c.Direction = config.Backward }, 5},
		"結合":     {func(c *config.Config) { c.Direction = config.Combined }, 5},
		"座標固定": {func(c *config.Config) {
			c.Mode, c.Antenna[0].PosType = config.FixedPos, config.PosFile
		}, 5},
		"1つだけ": {func(c *config.Config) {
			c.Mode, c.Direction, c.Output.StaticSingle = config.Static, config.Combined, true
		}, 1},
	} {
		t.Run(name, func(t *testing.T) {
			dir := write(t, files)
			c := options()
			c.Mode, c.NumFreq, c.Files.StaPos = config.DGPS, 1, filepath.Join(dir, "sta.pos")
			c.Antenna[1] = config.Antenna{PosType: config.PosXYZ, Pos: [3]float64(site.ECEF())}
			if x.set != nil {
				x.set(c)
			}
			rover := "rover.obs"
			if c.Mode == config.FixedPos {
				rover = "base.obs" // 名前のあるもの
			}
			msg, err := run(t, dir, &Job{Config: c}, rover, "base.obs", "a.nav")
			if strings.Contains(name, "代用") != strings.Contains(msg, "warning: no position for the base station, so the average of single positioning") || strings.Contains(msg, "error:") {
				t.Errorf("表示:\n%s", msg)
			} else if err != nil {
				t.Fatalf("%v\n%s", err, msg)
			}
			b, err := os.ReadFile(filepath.Join(dir, "out", "a.pos"))
			if err != nil {
				t.Fatal(err)
			}
			var tows []float64
			for _, l := range strings.Split(strings.TrimSpace(string(b)), "\n") {
				if l[0] == '%' {
					var g coord.Geodetic
					if _, s, ok := strings.Cut(l, "ref pos    :"); ok {
						if _, err := fmt.Sscan(s, &g.Lat, &g.Lon, &g.H); err != nil {
							t.Fatal(err)
						}
						g.Lat, g.Lon = g.Lat*coord.Deg, g.Lon*coord.Deg
						if d := g.ECEF().Sub(site.ECEF()).Norm(); d > 0.01 {
							t.Errorf("基準局の位置の誤差 %g m", d)
						}
					}
					continue
				}
				var week, q int
				var tow, lat, lon, h float64
				if _, err := fmt.Sscan(l, &week, &tow, &lat, &lon, &h, &q); err != nil {
					t.Fatal(err)
				}
				pos := coord.Geodetic{Lat: lat * coord.Deg, Lon: lon * coord.Deg, H: h}.ECEF()
				if d := pos.Sub(site.ECEF()).Norm(); d > 0.05 || (c.Mode == config.DGPS) != (q == 4) || q == 5 {
					t.Errorf("誤差 %g m: %s", d, l)
				}
				tows = append(tows, tow)
			}
			if len(tows) != x.lines || !strings.Contains(string(b), "% ref pos    :") {
				t.Fatalf("解 %d 件\n%s", len(tows), b)
			}
			for i := 1; i < len(tows); i++ {
				if want := map[bool]float64{false: 30, true: -30}[c.Direction == config.Backward]; tows[i]-tows[i-1] != want {
					t.Errorf("時刻の並び %v", tows)
				}
			}
		})
	}
}

func TestBaseMatcher(t *testing.T) {
	var base, reversed []epoch
	for _, s := range []float64{0, 30, 60} {
		e := epoch{day.Add(s), []gnss.Observation{{Time: day.Add(s)}}}
		base, reversed = append(base, e), append([]epoch{e}, reversed...)
	}
	const none = -1
	at := []float64{-5, 0, 10, 30.01, 59, 65}
	for name, x := range map[string]struct {
		interp, backward bool
		want             [6]float64
	}{
		"前向き":     {want: [6]float64{0, 0, 0, 30, 30, 60}},
		"前向き、補間":  {interp: true, want: [6]float64{0, 0, 30, 30, 60, none}},
		"後ろ向き":    {backward: true, want: [6]float64{0, 0, 30, 30, 60, 60}},
		"後ろ向き、補間": {interp: true, backward: true, want: [6]float64{none, 0, 0, 30, 30, 60}},
	} {
		m := baseMatcher{epochs: base, sign: 1, interp: x.interp}
		if x.backward {
			m.epochs, m.sign = reversed, -1
		}
		for i := range at {
			if x.backward {
				i = len(at) - 1 - i
			}
			got := float64(none)
			if o := m.match(day.Add(at[i])); o != nil {
				got = o[0].Time.Sub(day)
			}
			if got != x.want[i] {
				t.Errorf("%s、%g 秒: %g 秒の観測、正しくは %g 秒", name, at[i], got, x.want[i])
			}
		}
	}
	if (&baseMatcher{sign: 1}).match(day) != nil {
		t.Error("観測がありません")
	}
}

func TestCombine(t *testing.T) {
	r := site.ECEF()
	sol := func(sec float64, q solution.Status, dx, variance float64) located {
		v := float32(variance)
		return located{Solution: solution.Solution{Time: day.Add(sec), Status: q, Pos: coord.ECEF{r[0] + dx, r[1], r[2]},
			Vel: coord.ECEF{dx}, PosCov: solution.Cov{v, v, v}, VelCov: solution.Cov{v, v, v}}, base: r}
	}
	fwd := []located{sol(0, solution.Float, 1, 1), sol(30, solution.Fix, 0.01, 1e-4), sol(60, solution.Float, 1, 1), sol(90, solution.Fix, 0.5, 1e-4), sol(120, solution.Float, 1, 1)}
	bwd := []located{sol(-30, solution.Float, 2, 1), sol(0.01, solution.Float, 4, 2), sol(30, solution.Float, 1, 1), sol(60, solution.Fix, 0.02, 1e-4), sol(90, solution.Fix, 0, 1e-4)}
	want := []located{sol(-30, solution.Float, 2, 1), sol(0.005, solution.Float, 2, 2.0/3), sol(30, solution.Fix, 0.01, 1e-4),
		sol(60, solution.Fix, 0.02, 1e-4), sol(90, solution.Float, 0.25, 0.5e-4), sol(120, solution.Float, 1, 1)}
	check := func(c *config.Config, fwd, bwd, want []located) {
		t.Helper()
		i := 0
		err := combine(c, fwd, bwd, func(s *located) error {
			w := &want[i]
			i++
			if s.Status != w.Status || math.Abs(s.Time.Sub(w.Time)) > 1e-6 || s.Pos.Sub(w.Pos).Norm() > 1e-6 || s.base != w.base ||
				math.Abs(float64(s.PosCov[0]/w.PosCov[0]-1)) > 1e-5 || c.Dynamics == config.Accel && math.Abs(s.Vel[0]-w.Vel[0]) > 1e-6 {
				t.Errorf("%d 番目\n%+v\n%+v", i, *s, *w)
			}
			return nil
		})
		if err != nil || i != len(want) {
			t.Errorf("%d 件、%v", i, err)
		}
	}
	c := options()
	c.Mode, c.Dynamics = config.Kinematic, config.Accel
	check(c, fwd, bwd, want)

	// 止まっていれば、整数の解どうしが離れていても、種類は変えない。
	c.Mode = config.Static
	want[4].Status = solution.Fix
	check(c, fwd[3:4], bwd[4:], want[4:5])

	// 移動基線では、基線を平均して、前向きの基準局の位置に加える。
	c.Mode = config.MovingBase
	f, b := sol(0, solution.Fix, 10.01, 1e-4), sol(0, solution.Fix, 20, 1e-4)
	f.base[0], b.base[0] = r[0]+10, r[0]+19.99
	w := sol(0, solution.Fix, 10.01, 0.5e-4)
	w.base, w.Vel[0] = f.base, 15.005
	check(c, []located{f}, []located{b}, []located{w})
}

func TestLastSolution(t *testing.T) {
	var l lastSolution
	for _, x := range []struct {
		sec float64
		q   solution.Status
	}{{60, solution.Float}, {30, solution.Fix}, {0, solution.Float}, {90, solution.Fix}} {
		l.add(&located{Solution: solution.Solution{Time: day.Add(x.sec), Status: x.q, NumSat: int(x.sec)}})
	}
	if l.Status != solution.Fix || l.NumSat != 90 || l.Time != day.Add(30) {
		t.Errorf("%+v", l)
	}
}

func TestReadStation(t *testing.T) {
	const file = "% 注釈\n35 135 10\n36.5 140.25 100.5 tid1 % TID1\n-35 149 700 STR\n1 2 x bad\n"
	for name, want := range map[string]coord.Geodetic{
		"TID100AUS": {Lat: 36.5 * coord.Deg, Lon: 140.25 * coord.Deg, H: 100.5}, "str2": {Lat: -35 * coord.Deg, Lon: 149 * coord.Deg, H: 700}, "TID": {}, "": {},
	} {
		r, ok, err := readStation(strings.NewReader(file), name)
		if err != nil || ok != (want != coord.Geodetic{}) || ok && r.Sub(want.ECEF()).Norm() > 1e-6 {
			t.Errorf("%q: %v %v %v", name, r, ok, err)
		}
	}
	if _, _, err := readStation(strings.NewReader(file), "BAD1"); err == nil {
		t.Error("数値の誤りを見逃しています")
	}
}

func TestLocateErrors(t *testing.T) {
	c := options()
	c.Mode = config.Kinematic
	j := &Job{Config: c}
	d := &data{Data: new(auxdata.Data)}
	for p, want := range map[config.PosType]string{
		config.PosXYZ: "ant2-pos1", config.PosSingle: "single positioning", config.PosFile: "file-staposfile", config.PosRINEX: "observation file header", config.PosRTCM: "ant2-postype",
	} {
		c.Antenna[1] = config.Antenna{PosType: p}
		if _, err := j.locate(d, 1); err == nil || !strings.Contains(err.Error(), want) {
			t.Errorf("%v: %v", p, err)
		}
	}
	// 見出しの位置には、アンテナの偏心と高さを加える。
	c.Antenna[1].PosType = config.PosRINEX
	d.station[1] = gnss.Station{Pos: site.ECEF(), Delta: [3]float64{0.1, 0.2, 0.3}, Height: 1}
	r, err := j.locate(d, 1)
	if e := site.ToENU(r.Sub(site.ECEF())); err != nil || math.Abs(e[0]-0.1)+math.Abs(e[1]-0.2)+math.Abs(e[2]-1.3) > 1e-6 {
		t.Errorf("%v %v", e, err)
	}
	d.station[1].DeltaECEF = true
	if r, _ = j.locate(d, 1); math.Abs(r[2]-site.ECEF()[2]-0.3) > 1e-9 {
		t.Errorf("%v", r)
	}
}

// TestSession は、最後の解だけを、区間全体の整数を決めた解で置き換えることを確かめる。
func TestSession(t *testing.T) {
	// 第2周波数の観測は、第1周波数と同じ距離にする。cycle は、局ごとに時計とアンビギュイティを変える値。
	dual := func(n int, cycle float64) string {
		var s strings.Builder
		types := fmt.Sprintf("%-60sSYS / # / OBS TYPES\n%-60sSYS / # / OBS TYPES\n", "G    4 C1C L1C C2W L2W", "E    4 C1C L1C C5Q L5Q")
		fmt.Fprintf(&s, header, "OBSERVATION DATA", "M", types, "")
		for i := range n {
			at := day.Add(float64(i) * 30)
			obs := enginetest.Observe(enginetest.Constellation(), site.ECEF(), [3]float64{}, at, 1000, 12)
			c := at.Calendar()
			fmt.Fprintf(&s, "> %04d %02d %02d %02d %02d%11.7f  0%3d\n", c.Year, c.Month, c.Day, c.Hour, c.Min, c.Sec, len(obs))
			for _, o := range obs {
				r, f2, amb := o.Signal[0].Range+100*cycle, gnss.FreqL2, cycle*float64(o.Sat)
				if o.Sat.System() == gnss.Galileo {
					f2 = gnss.FreqL5
				}
				fmt.Fprintf(&s, "%v%14.3f  %14.3f  %14.3f  %14.3f  \n", o.Sat, r, r*gnss.FreqL1/coord.C+amb, r, r*f2/coord.C+2*amb)
			}
		}
		return s.String()
	}
	for _, x := range []struct {
		n    int
		want string
		last string // 最後の解の種類
	}{
		{5, "warning: session ambiguity resolution failed (fixed 0 of 0); the last solution is used as is\n", "2"},
		{200, "session ambiguity resolution: fixed ", "1"},
	} {
		dir := write(t, map[string]string{"rover.obs": dual(x.n, 3), "base.obs": dual(x.n, 1), "a.nav": navFile(0)})
		c := options()
		c.Mode, c.NumFreq, c.Iono, c.AR.Session = config.Static, 2, config.IonoFree, true
		c.Antenna[1] = config.Antenna{PosType: config.PosXYZ, Pos: [3]float64(site.ECEF())}
		msg, err := run(t, dir, &Job{Config: c}, "rover.obs", "base.obs", "a.nav")
		if err != nil || !strings.HasPrefix(msg, x.want) {
			t.Errorf("%v\n%s", err, msg)
		}
		b, err := os.ReadFile(filepath.Join(dir, "out", "a.pos"))
		if err != nil {
			t.Fatal(err)
		}
		var status []string
		for _, l := range strings.Split(strings.TrimSpace(string(b)), "\n") {
			if l[0] != '%' {
				status = append(status, strings.Fields(l)[5])
			}
		}
		if len(status) != x.n || status[x.n-2] != "2" || status[x.n-1] != x.last {
			t.Errorf("%d エポック: 解 %d 件、種類 %v", x.n, len(status), status)
		}
	}
}
