package spp

import (
	"errors"
	"math"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/quality"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

var (
	truth = coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}.ECEF()
	speed = [3]float64{3, -2, 1}
	when  = enginetest.T0.Add(1200)
)

func options() *config.Config {
	c := config.Default()
	c.Mode, c.Systems = config.Single, gnss.GPS|gnss.Galileo
	c.Iono, c.Trop, c.Eph = config.IonoBroadcast, config.TropSaastamoinen, config.EphBroadcast
	c.ElMask = 10 * coord.Deg
	return c
}

func solve(t *testing.T, c *config.Config, tab Tables, edit func([]gnss.Observation) []gnss.Observation) ([]gnss.Observation, []Satellite, solution.Solution, error) {
	t.Helper()
	b := enginetest.Constellation()
	nav := navstore.New()
	nav.PutBroadcast(b)
	obs := enginetest.Observe(b, truth, speed, when, 1000, 12)
	if len(obs) < 12 {
		t.Fatalf("衛星が %d 機しかありません", len(obs))
	}
	if edit != nil {
		obs = edit(obs)
	}
	var sol solution.Solution
	sats, err := New(c, tab).Solve(obs, nav, &sol)
	return obs, sats, sol, err
}

func distance(a, b coord.ECEF) float64 { return a.Sub(b).Norm() }

func TestSolve(t *testing.T) {
	obs, sats, sol, err := solve(t, options(), Tables{}, nil)
	if err != nil {
		t.Fatal(err)
	}
	if d := distance(sol.Pos, truth); d > 1e-3 {
		t.Errorf("位置の誤差 %g m", d)
	}
	if d := distance(sol.Vel, speed); d > 1e-3 {
		t.Errorf("速度 %v", sol.Vel)
	}
	if math.Abs(sol.ClockBias[0]*coord.C-1000) > 1e-3 || math.Abs(sol.ClockBias[2]*coord.C-12) > 1e-3 || sol.ClockBias[1] != 0 {
		t.Errorf("時計 %v", sol.ClockBias)
	}
	if d := sol.Time.Sub(when) + 1000/coord.C; math.Abs(d) > 1e-10 || sol.Status != solution.Single {
		t.Errorf("時刻 %v、種類 %v", sol.Time, sol.Status)
	}
	used := 0
	for i := range sats {
		if sats[i].Used {
			used++
			if math.Abs(sats[i].Residual) > 1e-3 {
				t.Errorf("%v の残差 %g m", obs[i].Sat, sats[i].Residual)
			}
		}
		if sats[i].Used != (sats[i].AzEl.El >= 10*coord.Deg) {
			t.Errorf("%v: 仰角 %g 度、使用 %v", obs[i].Sat, coord.ToDeg(sats[i].AzEl.El), sats[i].Used)
		}
	}
	if used != sol.NumSat {
		t.Errorf("使った衛星 %d 機、解では %d 機", used, sol.NumSat)
	}
}

func TestSolveErrors(t *testing.T) {
	for name, c := range map[string]struct {
		edit func([]gnss.Observation) []gnss.Observation
		opt  func(*config.Config)
		want string
	}{
		"衛星が足りない": {edit: func(o []gnss.Observation) []gnss.Observation { return o[:3] }, want: "not enough satellites"},
		"大きい残差":   {edit: func(o []gnss.Observation) []gnss.Observation { o[2].Signal[0].Range += 300; return o }, want: "residuals"},
		"GDOPの上限": {opt: func(c *config.Config) { c.MaxGDOP = 0.5 }, want: "GDOP"},
	} {
		cfg := options()
		if c.opt != nil {
			c.opt(cfg)
		}
		_, _, sol, err := solve(t, cfg, Tables{}, c.edit)
		if err == nil || !strings.Contains(err.Error(), c.want) || sol.Status != solution.None {
			t.Errorf("%s: %v、種類 %v", name, err, sol.Status)
		}
	}
	if _, _, _, err := solve(t, options(), Tables{}, func([]gnss.Observation) []gnss.Observation { return nil }); !errors.Is(err, ErrNoObservation) {
		t.Errorf("観測なし: %v", err)
	}
}

func TestExcludeFault(t *testing.T) {
	c := options()
	c.RAIM = true
	const bad = 4
	_, sats, sol, err := solve(t, c, Tables{}, func(o []gnss.Observation) []gnss.Observation {
		o[bad].Signal[0].Range += 300
		return o
	})
	if err != nil || distance(sol.Pos, truth) > 1e-3 {
		t.Fatalf("位置の誤差 %g m、%v", distance(sol.Pos, truth), err)
	}
	for i := range sats {
		if i == bad && sats[i].Used || i != bad && !sats[i].Used && sats[i].AzEl.El > 10*coord.Deg {
			t.Errorf("%d 番目の衛星の使用 %v", i, sats[i].Used)
		}
	}
}

func TestSelection(t *testing.T) {
	var ids []gnss.Sat
	base, _, _, _ := solve(t, options(), Tables{}, nil)
	for i := range base {
		ids = append(ids, base[i].Sat)
	}
	excl, err := quality.ReadExclusions(strings.NewReader("2026/08/05 00:00:00,," + ids[1].String()))
	if err != nil {
		t.Fatal(err)
	}
	c := options()
	c.ExclSats[ids[0]] = gnss.Exclude
	c.SNRMaskOn[0] = true
	for i := range c.SNRMask[0] {
		c.SNRMask[0][i] = 40
	}
	_, sats, sol, err := solve(t, c, Tables{Exclusions: excl}, func(o []gnss.Observation) []gnss.Observation {
		o[2].Signal[0].SNR = 39000
		o[3].Signal[0].Range = 0
		return append(o, o[len(o)-1]) // 重複した観測は、どちらも使わない
	})
	if err != nil || distance(sol.Pos, truth) > 1e-3 {
		t.Fatalf("位置の誤差 %g m、%v", distance(sol.Pos, truth), err)
	}
	for _, i := range []int{0, 1, 2, 3, len(sats) - 2, len(sats) - 1} {
		if sats[i].Used {
			t.Errorf("%d 番目の衛星を使っています", i)
		}
	}
}

func TestIonosphereFree(t *testing.T) {
	c := options()
	c.Iono = config.IonoFree
	const gamma = (gnss.FreqL1 / gnss.FreqL2) * (gnss.FreqL1 / gnss.FreqL2)
	c.Systems = gnss.GPS
	_, _, sol, err := solve(t, c, Tables{}, func(o []gnss.Observation) []gnss.Observation {
		var out []gnss.Observation
		for _, x := range o {
			if x.Sat.System() != gnss.GPS {
				continue
			}
			// L1 の群遅延を戻すと、2周波の結合で電離層と一緒に消える。
			p := x.Signal[0].Range + 5e-9*coord.C
			x.Signal[0].Range = p + 5
			x.Signal[1] = gnss.Signal{Code: gnss.ParseCode("2W"), Range: p + 5*gamma, SNR: 40000}
			out = append(out, x)
		}
		return out
	})
	// 試験の観測に入っている電離層遅延は残るので、大まかに確かめる。
	if err != nil || distance(sol.Pos, truth) > 15 {
		t.Errorf("位置の誤差 %g m、%v", distance(sol.Pos, truth), err)
	}
}
