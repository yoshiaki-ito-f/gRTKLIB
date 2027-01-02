package arcs

import (
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const base = kf.Key(20)

// scene は、真の位置 (1,2,3) m と、8つの弧の電離層フリー結合の位相バイアスを状態に持つ。位置の誤差
// (3 cm)は位相バイアスの誤差と相関していて、整数が決まれば小さくなる。
func scene() (*kf.State, []Arc) {
	s := kf.NewState(int(base) + MaxStored)
	for i := range kf.Key(3) {
		s.Init(i, float64(i+1), 1e-10)
	}
	l1, l2 := coord.C/gnss.FreqL1, coord.C/gnss.FreqL2
	var list []Arc
	for i := range 8 {
		k := kf.Key(3 + i)
		n1, n2 := float64(7*i-20), float64(4*i+3)
		ln, offset := NarrowLane(l1, l2, n1-n2)
		a := Arc{Group: 1, Lambda: [2]float64{l1, l2}, Duration: 3600}
		for e := range 60 {
			a.Wide.Add(gtime.FromGPS(2430, float64(30*e)), n1-n2+0.3, math.Pi/4)
		}
		s.Init(k, (n1-offset)*ln+5, 1e-10) // 5 m は、全衛星に共通の値
		list = append(list, a)
	}
	// 位置の誤差 e(標準偏差 1 cm)が、どの状態にも係数 h で入る。
	h := []float64{1, -1, 0.5}
	for i := range 8 {
		h = append(h, 0.3*math.Cos(float64(i)*2))
	}
	for i := range h {
		s.Set(kf.Key(i), s.X(kf.Key(i))+h[i]*0.02)
		for j := range h {
			s.AddCov(kf.Key(i), kf.Key(j), h[i]*h[j]*1e-4)
		}
	}
	return s, list
}

func active(list []Arc) (now []Active) {
	for i, a := range list {
		now = append(now, Active{Arc: a, Bias: kf.Key(3 + i)})
	}
	return now
}

func TestResolve(t *testing.T) {
	for name, x := range map[string]struct {
		end   int // 途切れた弧の数
		edit  func(s *kf.State, l []Arc)
		fixed int
		total int
	}{
		"すべて続いている":  {0, func(*kf.State, []Arc) {}, 7, 7},
		"一部が途切れた":   {5, func(*kf.State, []Arc) {}, 7, 7},
		"短い弧":       {5, func(_ *kf.State, l []Arc) { l[0].Duration, l[7].Duration = 60, 60 }, 5, 5},
		"周波数が違う":    {5, func(_ *kf.State, l []Arc) { l[0].Lambda[1] *= 0.96 }, 6, 6},
		"使わない衛星":    {5, func(_ *kf.State, l []Arc) { l[0].Group = -1 }, 6, 6},
		"ワイドレーンの端数": {5, func(_ *kf.State, l []Arc) { l[0].Wide.Value += 0.5 }, 6, 7},
		"整数に合わない弧":  {5, func(s *kf.State, _ []Arc) { s.Set(3, s.X(3)+0.05) }, 6, 7},
	} {
		s, list := scene()
		x.edit(s, list)
		r := NewStore(base)
		for i := range x.end {
			r.End(s, kf.Key(3+i), list[i])
			if s.Has(kf.Key(3 + i)) {
				t.Errorf("%s: 途切れた弧の状態が、もとの番号に残っています", name)
			}
		}
		now := active(list)
		for i := range x.end { // 次の弧が始まったばかり
			now[i].Duration = 0
		}
		sol := solution.Solution{Status: solution.PPP, Pos: coord.ECEF{s.X(0), s.X(1), s.X(2)}}
		res, ok := r.Resolve(s, 0, now, &sol)
		if d := sol.Pos.Sub(coord.ECEF{1, 2, 3}).Norm(); !ok || res.Fixed != x.fixed || res.Total != x.total || d > 6e-3 || sol.Status != solution.Fix {
			t.Errorf("%s: %+v %v、種類 %v、位置の差 %g m", name, res, ok, sol.Status, d)
		}
		if sol.PosCov[0] > 2e-5 {
			t.Errorf("%s: 分散 %g m²", name, sol.PosCov[0])
		}
	}
}

func TestResolveFailure(t *testing.T) {
	s, list := scene()
	sol := solution.Solution{Status: solution.PPP, Pos: coord.ECEF{9}}
	want := sol
	if res, ok := NewStore(base).Resolve(s, 0, active(list[:4]), &sol); ok || res.Fixed != 3 || sol != want {
		t.Errorf("整数が3個しか無いのに %+v %v %+v", res, ok, sol)
	}
	if res, ok := NewStore(base).Resolve(s, 0, nil, &sol); ok || res != (Result{}) || sol != want {
		t.Errorf("弧が無いのに %+v %v", res, ok)
	}
}

// TestShift は、全衛星に共通の変化を、途切れた弧にも加えることを確かめる。
func TestShift(t *testing.T) {
	s, list := scene()
	r := NewStore(base)
	r.End(s, 3, list[0])
	before := s.X(base)
	if r.Shift(s, 2.5); s.X(base) != before+2.5 {
		t.Errorf("%g が %g になりました", before, s.X(base))
	}
}
