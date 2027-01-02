package rtk

import (
	"errors"
	"math"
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

var (
	baseSite  = coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}
	roverSite = coord.Geodetic{Lat: 38.252 * coord.Deg, Lon: 140.843 * coord.Deg, H: 150}
)

// observe は、T0 の sec 秒後の、2周波の位相と擬似距離を誤差なしで作る。アンビギュイティは決まった整数。
func observe(b *navstore.Broadcast, site coord.Geodetic, rcv gnss.Receiver, sec, clock float64) []gnss.Observation {
	obs := enginetest.Observe(b, site.ECEF(), [3]float64{}, enginetest.T0.Add(sec), clock, 12)
	for i := range obs {
		o := &obs[i]
		o.Rcv = rcv
		second := "2W"
		if o.Sat.System() == gnss.Galileo {
			second = "5Q"
		}
		r := o.Signal[0].Range
		for f, c := range [...]gnss.Code{o.Signal[0].Code, gnss.ParseCode(second)} {
			n := float64(int(o.Sat)*(37+f*11) - 4000*int(rcv))
			o.Signal[f] = gnss.Signal{Code: c, SNR: 45000, Range: r, Phase: r*gnss.Frequency(o.Sat.System(), c, 0)/coord.C + n}
		}
	}
	return obs
}

func settings() *config.Config {
	c := config.DefaultNoFile()
	c.Mode, c.Systems, c.NumFreq = config.Kinematic, gnss.GPS|gnss.Galileo, 2
	c.Iono, c.Trop = config.IonoBroadcast, config.TropSaastamoinen
	c.AR.Mode = config.ARContinuous
	return c
}

// runner は、単独測位と相対測位を、エポックごとに続けて行う。
type runner struct {
	t     *testing.T
	cfg   *config.Config
	brdc  *navstore.Broadcast
	nav   *navstore.Store
	spp   *spp.Solver
	rtk   *Solver
	sol   solution.Solution
	start bool
	// edit は、作った観測を測位の前に書き換える。
	edit func(sec float64, rover, base []gnss.Observation)
}

func newRunner(t *testing.T, c *config.Config) *runner {
	if err := Check(c); err != nil {
		t.Fatal(err)
	}
	r := &runner{t: t, cfg: c, brdc: enginetest.Constellation(), nav: navstore.New(), spp: spp.New(c, spp.Tables{}),
		rtk: New(c, &Tables{Base: Station{Pos: baseSite.ECEF()}, Rover: Station{Pos: roverSite.ECEF()}})}
	r.nav.PutBroadcast(r.brdc)
	return r
}

func (r *runner) epoch(sec, baseSec float64) error {
	r.t.Helper()
	obs, ref := observe(r.brdc, roverSite, 1, sec, 1000), observe(r.brdc, baseSite, 2, baseSec, -2000)
	if r.edit != nil {
		r.edit(sec, obs, ref)
	}
	last := r.sol.Time
	sats, err := r.spp.Solve(obs, r.nav, &r.sol)
	if err != nil {
		r.t.Fatal(err)
	}
	r.sol.Status = solution.None
	tt := 0.0
	if r.start {
		tt = r.sol.Time.Sub(last)
	}
	r.start = true
	return r.rtk.Solve(obs, ref, sats, r.nav, &r.sol, tt)
}

func (r *runner) run(from, step float64, n int) {
	r.t.Helper()
	for i := range n {
		sec := from + step*float64(i)
		if err := r.epoch(sec, sec); err != nil {
			r.t.Fatalf("%g 秒: %v", sec, err)
		}
	}
}

func (r *runner) check(status solution.Status, limit float64) {
	r.t.Helper()
	want := roverSite.ECEF().Sub(baseSite.ECEF())
	if d := r.sol.Pos.Sub(r.rtk.Base()).Sub(want).Norm(); r.sol.Status != status || d > limit {
		r.t.Errorf("種類 %v、基線の差 %.4f m", r.sol.Status, d)
	}
	if r.sol.NumSat < 12 || !(r.sol.PosCov[0] > 0) {
		r.t.Errorf("衛星 %d 機、共分散 %v", r.sol.NumSat, r.sol.PosCov)
	}
}

// oneStep は、反復が1回のときの位置の誤差の上限(m)。乾燥大気の遅延は、単独測位の高さの誤差 3 m につき
// 約 1 mm 変わり、線形化に含まれない。
const oneStep = 6e-3

func TestModes(t *testing.T) {
	for name, x := range map[string]struct {
		set    func(*config.Config)
		status solution.Status
		limit  float64
	}{
		"キネマティック": {func(c *config.Config) {}, solution.Fix, oneStep},
		"スタティック":  {func(c *config.Config) { c.Mode = config.Static }, solution.Fix, oneStep},
		"DGPS":    {func(c *config.Config) { c.Mode = config.DGPS }, solution.DGPS, 0.02},
		"座標固定":    {func(c *config.Config) { c.Mode = config.FixedPos }, solution.Fix, 1e-3},
		"移動基線":    {func(c *config.Config) { c.Mode = config.MovingBase }, solution.Fix, oneStep},
		"移動基線の長さ": {func(c *config.Config) {
			c.Mode, c.BaseLen, c.BaseSig = config.MovingBase, roverSite.ECEF().Sub(baseSite.ECEF()).Norm(), 0.01
		}, solution.Fix, oneStep},
		"瞬時":       {func(c *config.Config) { c.AR.Mode = config.ARInstantaneous }, solution.Fix, oneStep},
		"保持":       {func(c *config.Config) { c.AR.Mode, c.AR.MinFix = config.ARFixHold, 3 }, solution.Fix, oneStep},
		"実数":       {func(c *config.Config) { c.AR.Mode = config.AROff }, solution.Float, 0.02},
		"動きのモデル":   {func(c *config.Config) { c.Dynamics = config.Accel }, solution.Fix, oneStep},
		"電離層推定":    {func(c *config.Config) { c.Iono = config.IonoEstimate }, solution.Fix, oneStep},
		"対流圏と勾配":   {func(c *config.Config) { c.Trop = config.TropZTDGrad }, solution.Fix, oneStep},
		"電離層フリー結合": {func(c *config.Config) { c.Iono, c.AR.Mode = config.IonoFree, config.AROff }, solution.Float, 0.05},
		"反復":       {func(c *config.Config) { c.NumIter = 3 }, solution.Fix, 1e-3},
		"潮汐":       {func(c *config.Config) { c.Tide = config.TideSolid }, solution.Fix, oneStep},
	} {
		t.Run(name, func(t *testing.T) {
			c := settings()
			x.set(c)
			r := newRunner(t, c)
			r.run(30, 30, 20)
			r.check(x.status, x.limit)

			st := r.rtk.Stat(&r.sol)
			if st.PPP != nil || st.Motion == nil || len(st.Trop) != map[bool]int{true: 2}[c.Trop.Estimated()] ||
				(len(st.Iono) > 0) != (c.Iono == config.IonoEstimate) || x.status == solution.Fix && math.Abs(st.Pos[0].Y-r.sol.Pos[0]) > 1e-9 {
				t.Errorf("統計 %+v", st)
			}
			for _, s := range r.rtk.Satellites(nil) {
				want := uint8(0)
				switch {
				case x.status == solution.Fix && name == "保持":
					want = ambHeld
				case x.status == solution.Fix:
					want = ambFixed
				}
				if g := s.Signals[0]; s.AzEl.El > 20*coord.Deg && (!s.Used || !g.Valid || g.Fix != want || g.SNR != 45000) {
					t.Errorf("%v: %+v", s.Sat, s)
				}
			}
		})
	}
}

// TestDynamicsCovariance は、間隔が長くて予測の分散が大きくなっても、更新の桁落ちで位置が固まらないことを
// 確かめる。MALIB では、30秒値で位置が動かなくなる。
func TestDynamicsCovariance(t *testing.T) {
	c := settings()
	c.Dynamics = config.Accel
	r := newRunner(t, c)
	r.run(30, 30, 60)
	r.check(solution.Fix, oneStep)
	if v := r.sol.Vel; math.Hypot(math.Hypot(v[0], v[1]), v[2]) > 0.01 {
		t.Errorf("速度 %v", v)
	}
	for i := range 3 {
		if s := math.Sqrt(float64(r.sol.PosCov[i])); !(s > 1e-4 && s < 0.05) {
			t.Errorf("標準偏差 %g m", s)
		}
	}
}

// slipAt は、sec 秒以後の、衛星 sat の周波数 f の位相を n cycle ずらす。flag なら、ずれた最初の
// エポックに受信機の知らせを付ける。
func slipAt(at float64, sat gnss.Sat, f int, n float64, flag bool) func(float64, []gnss.Observation, []gnss.Observation) {
	return func(sec float64, rover, _ []gnss.Observation) {
		for i := range rover {
			if g := &rover[i].Signal[f]; rover[i].Sat == sat && sec >= at {
				g.Phase += n
				if flag && sec == at {
					g.LLI = gnss.LLISlip
				}
			}
		}
	}
}

// highest は、仰角の高い GPS 衛星を返す。
func highest(r *runner) (sat gnss.Sat) {
	best := 0.0
	for _, s := range r.rtk.Satellites(nil) {
		if s.Sat.System() == gnss.GPS && s.AzEl.El > best {
			sat, best = s.Sat, s.AzEl.El
		}
	}
	return sat
}

func TestSlip(t *testing.T) {
	r := newRunner(t, settings())
	r.run(0, 30, 1)
	sat := highest(r)
	for name, x := range map[string]struct {
		from, step float64
		f          int
		flag       bool
		slips      [2]int
	}{
		"受信機の知らせ":       {30, 30, 1, true, [2]int{1, 1}}, // 周波数の間の差にも現れる
		"周波数の間の差":       {30, 30, 1, false, [2]int{1, 1}},
		"時刻を遡るときの知らせ":   {600, -30, 1, true, [2]int{1, 1}},
		"時刻を遡るときの周波数の差": {600, -30, 0, false, [2]int{1, 1}},
	} {
		t.Run(name, func(t *testing.T) {
			r := newRunner(t, settings())
			r.edit = slipAt(300, sat, x.f, 5, x.flag)
			for i := range 20 {
				sec := x.from + x.step*float64(i)
				if err := r.epoch(sec, sec); err != nil {
					t.Fatal(err)
				}
				if i > 5 {
					r.check(solution.Fix, oneStep)
				}
			}
			g := &r.rtk.tracks[sat].signal
			if g[0].NumSlip != x.slips[0] || g[1].NumSlip != x.slips[1] {
				t.Errorf("サイクルスリップ %d、%d 回", g[0].NumSlip, g[1].NumSlip)
			}
		})
	}

	// 両周波数が同じ距離だけずれると、周波数の差には現れない。受信機の知らせだけで見つける。時刻を
	// 遡るときは、知らせのあるエポックの次に処理するエポックが切れ目になる。
	for _, step := range []float64{30, -30} {
		r := newRunner(t, settings())
		r.edit = func(sec float64, rover, base []gnss.Observation) {
			for f := range 2 {
				freq := [...]float64{gnss.FreqL1, gnss.FreqL2}[f]
				slipAt(300, sat, f, 2*freq/10.23e6, true)(sec, rover, base)
			}
		}
		from := 300 - step*10
		for i := range 20 {
			sec := from + step*float64(i)
			if err := r.epoch(sec, sec); err != nil {
				t.Fatal(err)
			}
			if i > 5 {
				r.check(solution.Fix, oneStep)
			}
			want := 0
			if step > 0 && sec >= 300 || step < 0 && sec < 300 {
				want = 1
			}
			if n := r.rtk.tracks[sat].signal[0].NumSlip; n != want {
				t.Fatalf("間隔 %g 秒、%g 秒: サイクルスリップ %d 回", step, sec, n)
			}
		}
	}
}

// TestHalfCycle は、半サイクルの不定がある衛星の整数を決めないことを確かめる。
func TestHalfCycle(t *testing.T) {
	r := newRunner(t, settings())
	r.run(0, 30, 1)
	sat := highest(r)
	r = newRunner(t, settings())
	r.edit = func(_ float64, _, base []gnss.Observation) {
		for i := range base {
			if base[i].Sat == sat {
				base[i].Signal[0].LLI = gnss.LLIHalfCycle
				base[i].Signal[0].Phase += 0.5
			}
		}
	}
	// 基準局の同じエポックを続けて使っても、不定を忘れない。
	for i := range 20 {
		if err := r.epoch(float64(i)*5, float64(i/4)*20); err != nil {
			t.Fatal(err)
		}
	}
	if r.sol.Status != solution.Fix || r.rtk.tracks[sat].signal[0].Fix != ambFloat || r.rtk.tracks[sat].signal[1].Fix != ambFixed {
		t.Errorf("種類 %v、%v %+v", r.sol.Status, sat, r.rtk.tracks[sat].signal[:2])
	}
}

// TestTropMap は、写像関数の選択が、両局の対流圏遅延に効くことを確かめる。
func TestTropMap(t *testing.T) {
	c := settings()
	c.Trop = config.TropZTD
	low := coord.AzEl{El: 10 * coord.Deg}
	geoid, _ := coord.EmbeddedGeoid.Height(roverSite)
	ndry, nwet := model.TroposphereMapping(enginetest.T0, roverSite, low)
	gdry, gwet := model.GlobalMapping(enginetest.T0, roverSite, geoid, low)
	var res [2]float64
	for i, want := range [][2]float64{{ndry, nwet}, {gdry, gwet}} {
		g := *c
		g.TropMap = config.TropMap(i)
		r := newRunner(t, &g)
		r.run(0, 30, 10)
		r.check(solution.Fix, oneStep)
		r.rtk.time = enginetest.T0
		dry, _ := r.rtk.mapping(enginetest.T0, roverSite, low)
		if _, dx := r.rtk.wet(r.rtk.state, rover, roverSite, low); dry != want[0] || dx[0] != want[1] {
			t.Errorf("写像関数 %d: %g と %g、正解は %v", i, dry, dx[0], want)
		}
		res[i] = r.rtk.obs[rover][0].res[0]
	}
	if d := math.Abs(res[0] - res[1]); d == 0 || d > 0.1 {
		t.Errorf("NMF と GMF の残差の違い %g m", d)
	}
}

// TestSession は、途中で位相が切れた衛星も含めて、区間全体の整数を決めることを確かめる。
func TestSession(t *testing.T) {
	c := settings()
	c.Mode, c.Iono, c.Trop, c.AR.Session = config.Static, config.IonoFree, config.TropSaastamoinen, true
	r := newRunner(t, c)
	r.run(0, 30, 1)
	sat := highest(r)
	r = newRunner(t, c)
	r.edit = func(sec float64, rover, _ []gnss.Observation) {
		for i := range rover {
			if rover[i].Sat == sat && sec >= 900 {
				rover[i].Signal[0].Phase += 9
				if sec == 900 {
					rover[i].Signal[0].LLI = gnss.LLISlip
				}
			}
		}
	}
	r.run(0, 30, 200)
	if r.sol.Status != solution.Float {
		t.Errorf("エポックごとの解の種類 %v", r.sol.Status)
	}
	n := 0
	for i := range gnss.MaxSat {
		if r.rtk.state.X(keyBias(gnss.Sat(i+1), 0)) != 0 {
			n++
		}
	}
	res, ok := r.rtk.ResolveSession(&r.sol)
	if !ok || res.Fixed != res.Total || res.Total <= n-2 { // 2系統なので、いま見えている衛星だけなら n-2
		t.Errorf("%+v %v、見えている衛星 %d 機", res, ok, n)
	}
	r.check(solution.Fix, 2e-3)
}

// TestPartial は、整数に合わない衛星があるとき、pos2-arpartial で残りの衛星の整数を決めることを確かめる。
func TestPartial(t *testing.T) {
	for _, partial := range []bool{false, true} {
		c := settings()
		c.AR.Partial, c.AR.Mode, c.AR.MinFix = partial, config.ARFixHold, 1
		r := newRunner(t, c)
		r.run(0, 30, 1)
		low := gnss.Sat(0)
		el := math.Inf(1)
		for i := range r.rtk.pairs {
			if p := &r.rtk.pairs[i]; p.track.azel.El < el && p.track.azel.El >= c.AR.ElMask {
				low, el = p.sat, p.track.azel.El
			}
		}
		r = newRunner(t, c)
		r.edit = func(_ float64, rover, _ []gnss.Observation) {
			for i := range rover {
				if rover[i].Sat == low {
					rover[i].Signal[0].Phase += 0.5
					rover[i].Signal[1].Phase += 0.5
				}
			}
		}
		r.run(0, 30, 10)
		mark := r.rtk.tracks[low].signal[0].Fix
		if partial && (r.sol.Status != solution.Fix || r.sol.Ratio < 3 || mark != ambFloat) {
			t.Errorf("種類 %v、比 %.1f、%v の印 %d", r.sol.Status, r.sol.Ratio, low, mark)
		}
		if !partial && r.sol.Status != solution.Float {
			t.Errorf("使わない設定なのに、種類 %v", r.sol.Status)
		}
	}
}

// TestInterpolate は、基準局の観測の補間が、時刻の差による誤差を減らすことを確かめる。
func TestInterpolate(t *testing.T) {
	float := func(interp bool, step float64) float64 {
		c := settings()
		c.AR.Mode, c.InterpBase, c.Mode = config.AROff, interp, config.DGPS
		r := newRunner(t, c)
		for i := range 9 {
			sec := step * 15 * float64(i)
			k := sec / 30
			if interp { // 移動局の時刻の先
				k = step * math.Ceil(step*k)
			} else {
				k = step * math.Floor(step*k)
			}
			if err := r.epoch(600+sec, 600+k*30); err != nil {
				t.Fatal(err)
			}
		}
		if err := r.epoch(600+step*135, 600+step*map[bool]float64{true: 150, false: 120}[interp]); err != nil {
			t.Fatal(err)
		}
		if want := map[bool]float64{true: 15, false: 15}[interp]; math.Abs(r.rtk.age) != want {
			t.Errorf("時刻の差 %g s", r.rtk.age)
		}
		return r.sol.Pos.Sub(roverSite.ECEF()).Norm()
	}
	for _, step := range []float64{1, -1} {
		if a, b := float(true, step), float(false, step); a > 0.01 {
			t.Errorf("補間ありの誤差 %g m、なし %g m", a, b)
		}
	}
}

func TestErrors(t *testing.T) {
	r := newRunner(t, settings())
	b := r.brdc
	obs := observe(b, roverSite, 1, 60, 0)
	sats, err := r.spp.Solve(obs, r.nav, &r.sol)
	if err != nil {
		t.Fatal(err)
	}
	r.sol.Status = solution.None
	ref := observe(b, baseSite, 2, 60, 0)
	var gps, gal []gnss.Observation
	for i := range ref {
		if ref[i].Sat.System() == gnss.GPS {
			gps = append(gps, ref[i])
		}
	}
	for i := range obs {
		if obs[i].Sat.System() == gnss.Galileo {
			gal = append(gal, obs[i])
		}
	}
	for name, x := range map[string]struct {
		rover, base []gnss.Observation
		want        error
	}{
		"基準局なし":   {obs, nil, ErrNoBase},
		"古い":      {obs, observe(b, baseSite, 2, -60, 0), errAge},
		"共通の衛星なし": {gal, gps, errNoCommon},
		"衛星が足りない": {obs, ref[:3], errFew},
	} {
		sol := r.sol
		if err := r.rtk.Solve(x.rover, x.base, sats[:len(x.rover)], r.nav, &sol, 0); !errors.Is(err, x.want) || sol.Status != solution.None || sol.Pos != r.sol.Pos {
			t.Errorf("%s: %v、%v", name, err, sol.Status)
		}
	}
	if err := New(r.cfg, new(Tables)).Solve(obs, ref, sats, r.nav, &r.sol, 0); !errors.Is(err, errBasePos) {
		t.Error(err)
	}
	c := settings()
	c.Iono, c.NumFreq = config.IonoFree, 1
	if Check(c) == nil {
		t.Error("電離層フリー結合(dual-freq)に1周波だけを指定したのに、Check が誤りを返しません")
	}
}
