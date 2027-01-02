package pppar

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
)

// 電離層フリー結合の位相バイアスは、L1 と L2 の整数 N1、N2 の組み合わせで、そのままでは整数に
// ならない。衛星間の差をとり、ワイドレーン Nw = N1-N2 を先に決めると、残りは波長が
// λn = c/(f1+f2)(GPS の L1 と L2 で約 10.7 cm)の整数 N1 になる。
//
//	B = λn*N1 + f2²/(f1²-f2²)*λ2*Nw
//
// 右辺の第2項を引いて λn で割る計算を、pair の offset で行う。

// ionoFreePairs は、系と周波数の組み合わせが同じ衛星の間で、最も仰角の高い衛星を基準にした
// 組を作る。周波数が違うと、整数の前に掛かる波長が違い、差が整数にならない。
func (r *Resolver) ionoFreePairs(sats []Satellite) (pairs []pair) {
	var list []int
	for i := range sats {
		if o := &sats[i]; r.usable(o, o.System) && o.Lambda[0] > 0 && o.Lambda[1] > o.Lambda[0] && o.WideStd > 0 {
			list = append(list, i)
		}
	}
	byElevation(sats, list)
	type group struct {
		sys    gnss.System
		l1, l2 float64
	}
	refs := map[group]int{}
	for _, i := range list {
		o := &sats[i]
		if o.System == gnss.GLONASS { // 衛星ごとに周波数が違う
			continue
		}
		g := group{o.System, o.Lambda[0], o.Lambda[1]}
		if ref, ok := refs[g]; ok {
			pairs = append(pairs, pair{sat: i, ref: ref, el: o.El})
		} else if !o.IGSO3 {
			refs[g] = i
		}
	}
	return pairs
}

// ionoFree は、電離層フリー結合の位相バイアスを、ワイドレーン、ナローレーンの順に決める。
func (r *Resolver) ionoFree(sats []Satellite, s *kf.State, pos kf.Key) (res Result) {
	all := r.ionoFreePairs(sats)
	pairs := all[:0]
	for _, p := range all {
		o, ref := &sats[p.sat], &sats[p.ref]
		w := o.Wide - ref.Wide
		nw := math.Floor(w + 0.5)
		if math.Hypot(o.WideStd, ref.WideStd) > maxMeanStd || math.Abs(w-nw) > maxMeanFraction {
			continue
		}
		l1, l2 := o.Lambda[0], o.Lambda[1]
		p.offset = -float64(l1*l1) / (float64(l2*l2) - float64(l1*l1)) * l2 * nw / narrowLane(l1, l2)
		o.Fix[1], ref.Fix[1] = 1, 1
		pairs = append(pairs, p)
	}
	if len(pairs) < minAmbiguities || !(PositionStd(s, pos) < r.cfg.AR.CascadeThr[1]) {
		return res
	}
	for i := range sats {
		if o := &sats[i]; o.Lambda[0] > 0 && o.Lambda[1] > 0 {
			o.Lambda[0] = narrowLane(o.Lambda[0], o.Lambda[1])
		}
	}
	var list []ambiguity
	if list, res.Iterations, res.Ratio = r.narrow(sats, s, pairs); len(list) == 0 {
		return res
	}
	if r.constrain(sats, s, list, false) != nil || PositionStd(s, pos) > MaxStdFix {
		return res
	}
	for _, a := range list {
		sats[a.sat].Fix[0], sats[a.ref].Fix[0] = 2, 2
	}
	res.Level = Full
	return res
}

func narrowLane(l1, l2 float64) float64 { return l1 * l2 / (l1 + l2) }
