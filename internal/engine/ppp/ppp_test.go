package ppp

import (
	"errors"
	"math"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/spp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

var site = coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}

// observe は、T0 の sec 秒後の、2周波の位相と擬似距離を誤差なしで作る。位相のアンビギュイティは
// 衛星と周波数ごとに決まった整数。
func observe(b *navstore.Broadcast, sec float64) []gnss.Observation {
	when := enginetest.T0.Add(sec)
	obs := enginetest.Observe(b, site.ECEF(), [3]float64{}, when, 1000, 12)
	eph := map[gnss.Sat]*navstore.Ephemeris{}
	for i := range b.Eph {
		eph[b.Eph[i].Sat] = &b.Eph[i]
	}
	for i := range obs {
		o := &obs[i]
		tgd, second := eph[o.Sat].TGD[0], "2W"
		if o.Sat.System() == gnss.Galileo {
			tgd, second = eph[o.Sat].TGD[1], "5Q"
		}
		// Observe の擬似距離から、群遅延と L1 の電離層遅延を除き、対流圏遅延を写像関数によるものに替える。
		dir := site.AzEl(direction(b, o))
		iono := model.Klobuchar(when, &b.Params.Iono.GPS, site, dir)
		dry, wet := model.TroposphereMapping(when, site, dir)
		zhd := model.Saastamoinen(site, coord.AzEl{El: math.Pi / 2}, 0)
		base := o.Signal[0].Range - coord.C*tgd - iono - model.Saastamoinen(site, dir, 0.7) + zhd*dry + (model.ZenithDelay(when, site)-zhd)*wet
		for f, c := range [...]gnss.Code{o.Signal[0].Code, gnss.ParseCode(second)} {
			fr := gnss.Frequency(o.Sat.System(), c, 0)
			d := iono * (gnss.FreqL1 / fr) * (gnss.FreqL1 / fr)
			n := float64(int(o.Sat)*(37+f*11) - 4000)
			o.Signal[f] = gnss.Signal{Code: c, SNR: 45000, Range: base + d, Phase: (base-d)*fr/coord.C + n}
		}
	}
	return obs
}

func direction(b *navstore.Broadcast, o *gnss.Observation) coord.ECEF {
	nav := navstore.New()
	nav.PutBroadcast(b)
	s := New(settings(), new(Tables))
	s.obs = []observation{{Observation: o, track: new(track)}}
	s.locate(o.Time, nav, o.Time, config.EphBroadcast)
	_, los, _ := coord.Range(s.obs[0].orbit.Pos, site.ECEF())
	return los
}

func settings() *config.Config {
	c := config.Default()
	c.Mode, c.Systems, c.NumFreq = config.PPPStatic, gnss.GPS|gnss.Galileo, 2
	c.Eph, c.Iono, c.Trop = config.EphBroadcast, config.IonoEstimate, config.TropZTD
	c.ElMask, c.Interval = 10*coord.Deg, 30
	c.Windup, c.Tide, c.RejEclipse, c.AR.Mode = config.WindupOff, config.TideOff, false, config.AROff
	c.Noise.URARatio, c.Noise.PrnIono = 0, 0.01
	c.AR.Systems = gnss.GPS | gnss.Galileo
	return c
}

// receiver は、1つの受信機の処理。
type receiver struct {
	t   *testing.T
	b   *navstore.Broadcast
	nav *navstore.Store
	spp *spp.Solver
	ppp *Solver
	sol solution.Solution
	n   int
}

func newReceiver(t *testing.T, c *config.Config) *receiver {
	t.Helper()
	if err := Check(c); err != nil {
		t.Fatal(err)
	}
	r := &receiver{t: t, b: enginetest.Constellation(), nav: navstore.New(), spp: spp.New(c, spp.Tables{}), ppp: New(c, new(Tables))}
	r.nav.PutBroadcast(r.b)
	return r
}

// next は、30秒後のエポックを処理する。edit で観測を変える。
func (r *receiver) next(edit func([]gnss.Observation) []gnss.Observation) error {
	r.t.Helper()
	obs := observe(r.b, float64(r.n)*30)
	if edit != nil {
		obs = edit(obs)
	}
	last := r.sol.Time
	sats, err := r.spp.Solve(obs, r.nav, &r.sol)
	if err != nil {
		r.t.Fatal(err)
	}
	r.sol.Status = solution.None
	tt := 0.0
	if r.n++; r.n > 1 {
		tt = r.sol.Time.Sub(last)
	}
	return r.ppp.Solve(obs, sats, r.nav, &r.sol, tt)
}

func (r *receiver) run(n int) {
	r.t.Helper()
	for range n {
		if err := r.next(nil); err != nil {
			r.t.Fatalf("%d エポック目: %v", r.n, err)
		}
	}
}

func (r *receiver) distance() float64 { return r.sol.Pos.Sub(site.ECEF()).Norm() }

func TestFloat(t *testing.T) {
	for name, set := range map[string]func(*config.Config){
		"電離層推定":    func(*config.Config) {},
		"電離層フリー結合": func(c *config.Config) { c.Iono = config.IonoFree },
		"勾配":       func(c *config.Config) { c.Trop = config.TropZTDGrad },
		"キネマティック":  func(c *config.Config) { c.Mode = config.PPPKinematic },
		"動きのモデル":   func(c *config.Config) { c.Mode, c.Dynamics = config.PPPKinematic, config.Accel },
	} {
		t.Run(name, func(t *testing.T) {
			c := settings()
			set(c)
			r := newReceiver(t, c)
			r.run(40)
			if r.sol.Status != solution.PPP || r.distance() > 0.05 {
				t.Errorf("%v、位置の差 %.4f m", r.sol.Status, r.distance())
			}
			if r.sol.NumSat < 12 || r.sol.PosCov[0] <= 0 || math.Abs(r.sol.ClockBias[0]*coord.C-1000) > 0.1 {
				t.Errorf("衛星 %d 機、共分散 %v、時計 %v", r.sol.NumSat, r.sol.PosCov, r.sol.ClockBias)
			}
		})
	}
}

// TestTropMap は、写像関数の選択が、対流圏遅延を推定する PPP に効くことを確かめる。
func TestTropMap(t *testing.T) {
	c := settings()
	a := newReceiver(t, c)
	a.run(10)
	g := *c
	g.TropMap = config.TropGMF
	b := newReceiver(t, &g)
	b.run(10)
	// 2つの写像関数の差は、仰角 10 度で数 mm から数 cm。
	if d := a.sol.Pos.Sub(b.sol.Pos).Norm(); d < 1e-5 || d > 0.1 {
		t.Errorf("NMF と GMF の位置の差 %g m", d)
	}
	low := coord.AzEl{El: 10 * coord.Deg}
	for _, x := range []struct {
		m *receiver
		f func() (float64, float64)
	}{
		{a, func() (float64, float64) { return model.TroposphereMapping(enginetest.T0, site, low) }},
		{b, func() (float64, float64) {
			h, _ := coord.EmbeddedGeoid.Height(site)
			return model.GlobalMapping(enginetest.T0, site, h, low)
		}},
	} {
		w := (&measurement{s: x.m.ppp, time: enginetest.T0}).at(x.m.ppp.state, site.ECEF())
		d, _, _, _ := w.troposphere(low)
		dry, wet := x.f()
		if want := dry*w.dry + wet*(x.m.ppp.state.X(keyTrop)-w.dry); math.Abs(d-want) > 1e-6 {
			t.Errorf("遅延 %g m、正解は %g m", d, want)
		}
	}
}

func TestFix(t *testing.T) {
	for name, set := range map[string]func(*config.Config){
		"一括":       func(*config.Config) {},
		"段階的":      func(c *config.Config) { c.AR.Cascade = true },
		"保持":       func(c *config.Config) { c.AR.Mode = config.ARFixHold },
		"電離層フリー結合": func(c *config.Config) { c.Iono = config.IonoFree },
	} {
		t.Run(name, func(t *testing.T) {
			c := settings()
			c.AR.Mode = config.ARContinuous
			set(c)
			r := newReceiver(t, c)
			r.run(40)
			if r.sol.Status != solution.Fix || r.distance() > 0.01 || r.sol.Ratio < 3 {
				t.Errorf("%v、位置の差 %.4f m、比 %.1f", r.sol.Status, r.distance(), r.sol.Ratio)
			}
			fixed := 0
			for _, s := range r.ppp.Satellites(nil) {
				if s.Signals[0].Fix == 2 {
					fixed++
				}
			}
			if fixed < 8 {
				t.Errorf("整数を決めた衛星が %d 機", fixed)
			}
			if held := r.ppp.state.Var(keyPos) == r.ppp.fixed.Var(keyPos); held && c.AR.Mode != config.ARFixHold {
				t.Error("保持しない設定で、実数の解を置き換えています")
			}
		})
	}
}

// TestWideLaneMean は、サイクルスリップで、ワイドレーンの平均を取り直すことを確かめる。
func TestWideLaneMean(t *testing.T) {
	c := settings()
	c.Iono, c.AR.Mode = config.IonoFree, config.ARContinuous
	r := newReceiver(t, c)
	r.run(40)
	var sat gnss.Sat
	highest := 0.0
	for i := range r.ppp.obs {
		if o := &r.ppp.obs[i]; o.azel.El > highest {
			sat, highest = o.Sat, o.azel.El
		}
	}
	before := r.ppp.tracks[sat].arc.Wide
	slip := func(obs []gnss.Observation) []gnss.Observation {
		for i := range obs {
			if obs[i].Sat == sat {
				obs[i].Signal[0].Phase += 7
			}
		}
		return obs
	}
	for range 3 {
		if err := r.next(slip); err != nil {
			t.Fatal(err)
		}
	}
	after := r.ppp.tracks[sat].arc.Wide
	if d := after.Value - before.Value; math.Abs(d-7) > 0.01 || after.Std() < 0.4 || before.Std() > 0.16 {
		t.Errorf("平均 %+v が %+v になりました", before, after)
	}
	if r.sol.Status != solution.Fix || r.distance() > 0.01 {
		t.Errorf("%v、位置の差 %.4f m", r.sol.Status, r.distance())
	}
}

// TestSession は、途中で位相が切れた衛星も含めて、区間全体の整数を決めることを確かめる。
func TestSession(t *testing.T) {
	c := settings()
	c.Iono, c.AR.Mode, c.AR.Session = config.IonoFree, config.ARContinuous, true
	r := newReceiver(t, c)
	r.run(30)
	sat := r.ppp.obs[0].Sat
	for range 150 {
		if err := r.next(func(obs []gnss.Observation) []gnss.Observation {
			for i := range obs {
				if obs[i].Sat == sat {
					obs[i].Signal[0].Phase += 7
				}
			}
			return obs
		}); err != nil {
			t.Fatal(err)
		}
	}
	n := 0
	for i := range gnss.MaxSat {
		if r.ppp.state.X(keyBias(gnss.Sat(i+1), 0)) != 0 {
			n++
		}
	}
	res, ok := r.ppp.ResolveSession(&r.sol)
	if !ok || res.Fixed < 8 || res.Total <= n-2 || r.sol.Status != solution.Fix || r.distance() > 0.01 {
		t.Errorf("%+v %v、見えている衛星 %d 機。%v、位置の差 %.4f m", res, ok, n, r.sol.Status, r.distance())
	}
}

func TestOutlierAndSlip(t *testing.T) {
	r := newReceiver(t, settings())
	r.run(20)
	state := func(s gnss.Sat) solution.SatStatus {
		for _, x := range r.ppp.Satellites(nil) {
			if x.Sat == s {
				return x
			}
		}
		t.Fatalf("%v がありません", s)
		return solution.SatStatus{}
	}
	var bad, slip gnss.Sat
	err := r.next(func(obs []gnss.Observation) []gnss.Observation {
		bad, slip = obs[3].Sat, obs[5].Sat
		obs[3].Signal[0].Range += 8 // スリップとはみなされない、擬似距離だけの誤差
		obs[3].Signal[1].Range += 8
		obs[5].Signal[0].Phase += 1000
		return obs
	})
	if err != nil || r.distance() > 0.05 {
		t.Fatalf("%v、位置の差 %.4f m", err, r.distance())
	}
	if s := state(bad).Signals; s[0].Valid || s[1].NumRej != 1 {
		t.Errorf("外れた衛星 %+v", s)
	}
	if s := state(slip).Signals; !s[0].Valid || s[0].NumSlip != 1 || s[1].NumSlip != 1 {
		t.Errorf("スリップした衛星 %+v", s)
	}
}

func TestFewSatellites(t *testing.T) {
	r := newReceiver(t, settings())
	r.run(3)
	before := r.sol.Pos
	err := r.next(func(obs []gnss.Observation) []gnss.Observation {
		for i := range obs[6:] {
			obs[6+i].Signal[1].Phase = 0
		}
		return obs
	})
	if !errors.Is(err, errFewSatellites) || r.sol.Status != solution.None {
		t.Errorf("%v、%v", err, r.sol.Status)
	}
	if b := r.ppp.Recorder(1).AppendEpoch(nil, enginetest.T0); len(b) != 0 {
		t.Errorf("解けないエポックの状態を書いています: %.40s", b)
	}
	if r.run(1); r.sol.Pos.Sub(before).Norm() > 1 {
		t.Error("次のエポックで戻りません")
	}
}

// TestSubstitute は、SSR が無いときに、放送暦で解くことを確かめる。
func TestSubstitute(t *testing.T) {
	c := settings()
	c.Eph, c.Subopt = config.EphSSRAPC, config.SubBrdc
	r := newReceiver(t, c)
	r.run(3)
	if r.sol.Status != solution.DGPS || r.sol.Substitute != uint8(config.SubBrdc) {
		t.Errorf("%v、代替 %d", r.sol.Status, r.sol.Substitute)
	}
	if st := r.ppp.Stat(&r.sol); !st.PPP.SSR || st.PPP.Substitute != int(config.SubBrdc) {
		t.Errorf("統計 %+v", st.PPP)
	}
}

func TestCheck(t *testing.T) {
	for want, set := range map[string]func(*config.Config){
		"pos1-frequency": func(c *config.Config) { c.NumFreq = 1 },
		"pos1-ionoopt":   func(c *config.Config) { c.Iono = config.IonoOff },
		"pos1-tropopt":   func(c *config.Config) { c.Trop = config.TropOff },
		"ant1-postype":   func(c *config.Config) { c.Mode, c.Antenna[0].PosType = config.PPPFixed, config.PosSingle },
	} {
		c := settings()
		set(c)
		if err := Check(c); err == nil || !strings.Contains(err.Error(), want) {
			t.Errorf("%s: %v", want, err)
		}
	}
}

func TestRecorder(t *testing.T) {
	c := settings()
	c.NumFreq = 3
	r := newReceiver(t, c)
	r.run(1)
	rec := r.ppp.Recorder(3)
	head := strings.Split(strings.TrimSuffix(string(rec.AppendHeader(nil)), "\n"), ",")
	row := strings.Split(strings.TrimSuffix(string(rec.AppendEpoch(nil, enginetest.T0)), "\n"), ",")
	n := 3 + gnss.NumClocks + 1 + gnss.MaxSat + gnss.NumClocks + 3*gnss.MaxSat
	if len(head) != 2+2*n || len(row) != len(head) {
		t.Fatalf("見出し %d 列、値 %d 列、正しくは %d 列", len(head), len(row), 2+2*n)
	}
	for i := 2 + n; i < len(head); i++ { // 分散の列は、見出しと値の幅をそろえる
		if len(head[i]) != 14 || len(row[i]) != 14 {
			t.Fatalf("%d 列目 %q %q", i, head[i], row[i])
		}
	}
	if head[2] != "          POS-X" || strings.TrimSpace(row[1]) != "6" {
		t.Errorf("%q %q", head[2], row[1])
	}
	if tail := strings.Split(string(rec.AppendTrailer(nil)), "\n"); len(tail) != n+2 || !strings.HasPrefix(tail[0], "#(ccov) cPOS-X,") {
		t.Errorf("共分散 %d 行 %.40q", len(tail), tail[0])
	}
	if b := r.ppp.Recorder(1).AppendTrailer(nil); len(b) != 0 {
		t.Error("詳しさ 1 で共分散を書いています")
	}
}

// TestSlipDirection は、時刻を遡る処理では、受信機のスリップの知らせを次のエポックで使うことを確かめる。
func TestSlipDirection(t *testing.T) {
	for tt, want := range map[float64][4]gnss.LLI{30: {0, 1, 0, 0}, -30: {0, 0, 1, 0}} {
		s := New(settings(), new(Tables))
		s.tt = tt
		tr := new(track)
		for i, lli := range []gnss.LLI{0, gnss.LLISlip, 0, 0} {
			tr.signal[0].Slip = 0
			o := observation{Observation: &gnss.Observation{}, track: tr}
			o.Signal[0].Phase, o.Signal[0].LLI = 1, lli
			if s.detectSlip(&o); tr.signal[0].Slip != want[i] {
				t.Errorf("間隔 %g 秒の %d 番目: %d", tt, i+1, tr.signal[0].Slip)
			}
		}
	}
}
