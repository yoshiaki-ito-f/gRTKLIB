package pppar

import (
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
)

// scene は、GPS 7機の位相バイアスを状態に持つ。position は位置の標準偏差、err は 1機の
// バイアスに加える誤差(cycle)。
func scene(position float64, err float64) ([]Satellite, *kf.State) {
	s := kf.NewState(100)
	for i := range kf.Key(3) {
		s.Init(i, 1, position*position)
	}
	var sats []Satellite
	for i := range 7 {
		o := Satellite{Sat: gnss.Sat(i + 1), System: gnss.GPS, El: float64(20+10*i) * coord.Deg}
		for f, fr := range []float64{gnss.FreqL1, gnss.FreqL2} {
			l := coord.C / fr
			o.Valid[f], o.Phase[f], o.Lambda[f], o.Bias[f] = true, true, l, kf.Key(10+f*10+i)
			n := float64(5*i+f+3) + 0.31 // 0.31 は、全衛星に共通の受信機の端数
			if i == 2 {
				n += err
			}
			s.Init(o.Bias[f], n*l, 0.0004)
		}
		sats = append(sats, o)
	}
	return sats, s
}

func settings(cascade bool) *config.Config {
	c := config.Default()
	c.NumFreq = 2
	c.AR.Mode, c.AR.Systems, c.AR.Cascade = config.ARContinuous, gnss.GPS, cascade
	c.AR.MaxIter, c.AR.Ratio, c.AR.CascadeThr = 10, 3, [2]float64{3, 1}
	return c
}

func TestResolve(t *testing.T) {
	for _, cascade := range []bool{false, true} {
		sats, s := scene(0.05, 0.04)
		r := New(settings(cascade)).Resolve(sats, s, 0)
		if r.Level != Full || r.Ratio < 3 {
			t.Fatalf("段階的=%v: %+v", cascade, r)
		}
		for i := range sats {
			if sats[i].Fix[0] != 2 {
				t.Errorf("段階的=%v: %v の印 %v", cascade, sats[i].Sat, sats[i].Fix)
			}
			// 衛星間の差は整数になる。
			ref := sats[6]
			d := s.X(sats[i].Bias[0])/sats[i].Lambda[0] - s.X(ref.Bias[0])/ref.Lambda[0]
			if math.Abs(d-math.Round(d)) > 2e-3 {
				t.Errorf("段階的=%v: %v の差 %g", cascade, sats[i].Sat, d)
			}
		}
	}
}

func TestResolveFailure(t *testing.T) {
	// 位置が収束していなければ、ワイドレーンだけを決める。
	sats, s := scene(2, 0)
	if r := New(settings(true)).Resolve(sats, s, 0); r.Level != WideLane || sats[0].Fix != [MaxFreq]uint8{0, 1} {
		t.Errorf("%+v、印 %v", r, sats[0].Fix)
	}
	c := settings(true)
	c.PPPOpt = "-AR_NOFIX_WL"
	sats, s = scene(2, 0)
	if r := New(c).Resolve(sats, s, 0); r.Level != None {
		t.Errorf("-AR_NOFIX_WL: %+v", r)
	}
	// 1機の誤差が大きければ、その衛星を外して決める。
	sats, s = scene(0.05, 0.5)
	if r := New(settings(true)).Resolve(sats, s, 0); r.Level != Full || r.Iterations == 0 {
		t.Errorf("外れた衛星: %+v", r)
	}
	for _, cascade := range []bool{false, true} { // 3組では決めない
		sats, s = scene(0.05, 0)
		if !cascade {
			for i := range sats {
				sats[i].Valid[1] = false
			}
		}
		if r := New(settings(cascade)).Resolve(sats[:4], s, 0); r.Level == Full {
			t.Errorf("段階的=%v: 衛星が足りないのに %+v", cascade, r)
		}
		if r := New(settings(cascade)).Resolve(nil, s, 0); r.Level != None {
			t.Errorf("段階的=%v: 衛星が無いのに %+v", cascade, r)
		}
	}
}

// freeScene は、GPS 7機の電離層フリー結合の位相バイアスを状態に持つ。衛星 i の整数は、第1周波数が
// 5i+3、第2周波数が 2i+4。odd の衛星は第2周波数が L5。
func freeScene(position float64, odd map[int]bool) ([]Satellite, *kf.State) {
	sats, s := scene(position, 0)
	for i := range sats {
		o, f1, f2 := &sats[i], gnss.FreqL1, gnss.FreqL2
		if odd[i] {
			f2 = gnss.FreqL5
		}
		n1, n2 := float64(5*i+3), float64(2*i+4)
		b := (f1*coord.C*n1 - f2*coord.C*n2) / (f1*f1 - f2*f2)
		s.Init(o.Bias[0], b+0.031, 0.0001) // 0.031 は、全衛星に共通の受信機の端数(m)
		o.Lambda[1] = coord.C / f2
		o.Wide, o.WideStd = n1-n2+0.4+0.05*float64(i%3), 0.1
	}
	return sats, s
}

func TestIonoFree(t *testing.T) {
	c := settings(false)
	c.Iono = config.IonoFree
	bias := func(s *kf.State, a, b int) float64 { // 2機の整数の差の、もとの値との差(m)
		_, org := freeScene(0.05, nil)
		sats, _ := scene(1, 0)
		ka, kb := sats[a].Bias[0], sats[b].Bias[0]
		return (s.X(ka) - s.X(kb)) - (org.X(ka) - org.X(kb))
	}
	sats, s := freeScene(0.05, nil)
	s.Set(sats[2].Bias[0], s.X(sats[2].Bias[0])+0.01)
	if r := New(c).Resolve(sats, s, 0); r.Level != Full || r.Ratio < 3 {
		t.Fatalf("%+v", r)
	}
	for i := range sats {
		if d := bias(s, i, 6); sats[i].Fix != [MaxFreq]uint8{2, 1} || math.Abs(d) > 1e-3 {
			t.Errorf("%v: 印 %v、差 %g m", sats[i].Sat, sats[i].Fix, d)
		}
	}

	// 第2周波数が違う衛星とは組にしない。
	sats, s = freeScene(0.05, map[int]bool{6: true, 1: true})
	for _, p := range New(c).ionoFreePairs(sats) {
		if sats[p.sat].Lambda != sats[p.ref].Lambda {
			t.Errorf("%v と %v を組にしました", sats[p.sat].Sat, sats[p.ref].Sat)
		}
	}
	if r := New(c).Resolve(sats, s, 0); r.Level != Full {
		t.Errorf("周波数の混在: %+v", r)
	}

	for name, edit := range map[string]func([]Satellite){
		"ワイドレーンの端数": func(l []Satellite) { l[0].Wide += 0.4 },
		"短い平均":      func(l []Satellite) { l[0].WideStd = 0.35 },
		"平均なし":      func(l []Satellite) { l[0].WideStd = 0 },
	} {
		sats, s = freeScene(0.05, nil)
		edit(sats)
		if r := New(c).Resolve(sats, s, 0); r.Level != Full || sats[0].Fix != [MaxFreq]uint8{} || sats[1].Fix[0] != 2 {
			t.Errorf("%s: %+v、印 %v", name, r, sats[0].Fix)
		}
	}
	sats, s = freeScene(2, nil) // 位置が収束していない
	if r := New(c).Resolve(sats, s, 0); r.Level != None {
		t.Errorf("収束前: %+v", r)
	}
	sats, s = freeScene(0.05, nil)
	if r := New(c).Resolve(sats[:4], s, 0); r.Level != None {
		t.Errorf("衛星が足りないのに %+v", r)
	}
}
