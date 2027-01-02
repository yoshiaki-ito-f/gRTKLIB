package rtk

import (
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

func nlosSettings(mode config.PosMode, on bool) *config.Config {
	c := settings()
	c.Mode, c.NLOS, c.NoChiTest = mode, on, true
	c.AR.Mode, c.AR.Partial = config.ARFixHold, true
	return c
}

// reflect は、移動局の衛星 sats の位相と擬似距離を、経路が extra(m)長い反射波にする。
func reflect(sats map[gnss.Sat]bool, extra float64) func(float64, []gnss.Observation, []gnss.Observation) {
	return func(_ float64, rover, _ []gnss.Observation) {
		for i := range rover {
			if !sats[rover[i].Sat] {
				continue
			}
			for f := range 2 {
				g := &rover[i].Signal[f]
				g.Range += extra
				g.Phase += extra * gnss.Frequency(rover[i].Sat.System(), g.Code, 0) / coord.C
			}
		}
	}
}

// some は、見えている衛星から3機を選ぶ。
func some(t *testing.T) map[gnss.Sat]bool {
	r := newRunner(t, settings())
	r.run(0, 1, 1)
	sats := map[gnss.Sat]bool{}
	for i := 1; i < len(r.rtk.pairs) && len(sats) < 3; i += 4 {
		sats[r.rtk.pairs[i].sat] = true
	}
	return sats
}

// TestNLOS は、反射波の衛星が混ざっても、kinematic と static の両方で正しい整数が決まることを確かめる。
func TestNLOS(t *testing.T) {
	sats := some(t)
	for _, mode := range []config.PosMode{config.Kinematic, config.Static} {
		for _, on := range []bool{false, true} {
			r := newRunner(t, nlosSettings(mode, on))
			r.edit = reflect(sats, 23.4)
			r.run(0, 1, 20)
			d := r.sol.Pos.Sub(roverSite.ECEF()).Norm()
			if on && (r.sol.Status != solution.Fix || d > oneStep) {
				t.Errorf("%v: 種類 %v、誤差 %.4f m", mode, r.sol.Status, d)
			}
			if !on && d < 0.1 {
				t.Errorf("%v: 使わない設定なのに、誤差 %.4f m", mode, d)
			}
			for i := range r.rtk.pairs {
				if p := &r.rtk.pairs[i]; p.track.reflected != (on && sats[p.sat]) {
					t.Errorf("%v: %v の印 %v", mode, p.sat, p.track.reflected)
				}
			}
			if !on {
				continue
			}
			r.edit = nil // 直接波に戻ってしばらくすれば、また使う
			r.run(20, 1, 20)
			for i := range r.rtk.pairs {
				if p := &r.rtk.pairs[i]; p.track.reflected {
					t.Errorf("%v: 直接波の %v を使わない", mode, p.sat)
				}
			}
		}
	}
}

// TestNLOSSingleFrequency は、2周波のそろう衛星が足りなくても解けることを確かめる。
func TestNLOSSingleFrequency(t *testing.T) {
	r := newRunner(t, nlosSettings(config.Static, true))
	r.edit = func(_ float64, rover, _ []gnss.Observation) {
		for i := range rover {
			rover[i].Signal[1] = gnss.Signal{}
		}
	}
	r.run(0, 30, 10)
	r.check(solution.Fix, oneStep)
}

func TestSNRFactor(t *testing.T) {
	for _, c := range []struct {
		snr  float64
		code bool
		want float64
	}{{0, true, 1}, {50, true, 1}, {38, true, 10}, {42, false, 1}, {32, false, 10}} {
		if got := snrFactor(c.snr, c.code); math.Abs(got-c.want) > 1e-12 {
			t.Errorf("%g dBHz: %g", c.snr, got)
		}
	}
}

// TestUncertain は、衛星の配置が悪く、位置の不確かな固定解を採らないことを確かめる。
func TestUncertain(t *testing.T) {
	r := newRunner(t, nlosSettings(config.Kinematic, true))
	for _, c := range []struct {
		std  float64
		want bool
	}{{0.03, false}, {0.05, true}} {
		for i := range kf.Key(3) {
			r.rtk.fixed.Init(keyPos+i, 1, c.std*c.std)
		}
		if got := r.rtk.uncertain(); got != c.want {
			t.Errorf("各軸 %g m: %v", c.std, got)
		}
	}
}
