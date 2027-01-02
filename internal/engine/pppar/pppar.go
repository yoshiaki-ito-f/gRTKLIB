// Package pppar は、PPP の位相バイアスの整数を決め、決めた整数で状態を拘束する(PPP-AR)。
package pppar

import (
	"math"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/lambda"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

// MaxFreq は、使う周波数の数の上限。
const MaxFreq = 4

// MaxStdFix は、固定解とみなす位置の標準偏差の上限(m)。
const MaxStdFix = 0.15

const (
	minAmbiguities = 4     // 整数の探索に要る組の数
	constraintStd  = 0.003 // 一括で決めた整数による拘束の標準偏差(cycle)
	maxRatio       = 999.9
	reducedEl      = math.Pi / 2 // 先に外す衛星の仰角から引く値

	// 段階的に決める方法
	maxFraction   = 0.20 // ワイドレーンの、整数との差の上限(cycle)
	maxStd        = 1.00 // ワイドレーンの標準偏差の上限(cycle)
	minMatchRate  = 0.10 // 2つの候補の一致する割合がこれを下回れば、固定しない
	highMatchRate = 0.90 // 同じく上回れば、比のしきい値を下げる
	cascadeStd    = 0.01 // 拘束の標準偏差(cycle)
	beidouStd     = 0.05
	b2aStd        = 0.10
	extraWideStd  = 0.10 // GPS と BeiDou の超ワイドレーン
	galE6Std      = 0.10

	// 電離層フリー結合
	maxMeanStd      = 0.30 // 平均したワイドレーンの、衛星間の差の標準偏差の上限(cycle)
	maxMeanFraction = 0.25 // その、整数との差の上限(cycle)
)

// 組の数が少ないときに、比のしきい値に掛ける係数。添字は、組の数から minAmbiguities を引いたもの。
var (
	batchFactor   = [...]float64{3, 2.5, 2, 1.5, 1.2}
	cascadeFactor = [...]float64{5, 5, 3, 2, 1.5}
)

// Satellite は、1機の衛星の入力と、整数を決めた印。
type Satellite struct {
	Sat      gnss.Sat
	System   gnss.System // BeiDou-2 と BeiDou-3 を区別する
	IGSO3    bool        // BeiDou-3 の IGSO 衛星。基準に選ばない
	El       float64     // 仰角(rad)
	Excluded bool
	Valid    [MaxFreq]bool    // 位相を PPP に使った
	Phase    [MaxFreq]bool    // 位相の観測がある
	Lambda   [MaxFreq]float64 // 波長(m)。使えなければ 0
	Bias     [MaxFreq]kf.Key  // 位相バイアスの状態

	// Wide と WideStd は、観測から平均で求めたワイドレーンのアンビギュイティと、その標準偏差
	// (cycle)。電離層フリー結合で使う。平均が無ければ、WideStd は 0。
	Wide, WideStd float64

	// Fix は、整数を決めた印(1:ワイドレーン、2:単独の整数)。Resolve が書き換える。
	Fix [MaxFreq]uint8
}

// Level は、決めた整数の段階。
type Level int

const (
	None     Level = iota
	WideLane       // ワイドレーンだけ
	Full
)

// Result は、整数を決めた結果。
type Result struct {
	Level            Level
	Ratio, Threshold float64
	Iterations       int // 段階的な方法で、衛星を外して探索し直した回数
}

// Resolver は、整数を決める計算の作業領域を持つ。並行に使ってはならない。
type Resolver struct {
	cfg      *config.Config
	keepWide bool // ワイドレーンだけの解も使う
	filter   kf.Filter
	obs      kf.Obs
	saved    *kf.State
}

// New は Resolver を作る。
func New(cfg *config.Config) *Resolver {
	return &Resolver{cfg: cfg, keepWide: !strings.Contains(cfg.PPPOpt, "-AR_NOFIX_WL")}
}

// Resolve は、整数を決めて s を拘束する。pos は位置の状態の先頭。None を返したときの s の
// 値は使えない。
func (r *Resolver) Resolve(sats []Satellite, s *kf.State, pos kf.Key) Result {
	if r.cfg.Iono == config.IonoFree {
		return r.ionoFree(sats, s, pos)
	}
	if r.cfg.AR.Cascade {
		return r.cascade(sats, s, pos)
	}
	return r.batch(sats, s)
}

func (r *Resolver) elMask() float64 { return max(r.cfg.AR.ElMask, r.cfg.ElMask) }

func (r *Resolver) numFreq() int { return min(r.cfg.NumFreq, MaxFreq) }

// PositionStd は、位置の3次元の標準偏差(m)を返す。
func PositionStd(s *kf.State, pos kf.Key) float64 {
	return math.Sqrt(s.Var(pos) + s.Var(pos+1) + s.Var(pos+2))
}

// byElevation は、衛星の番号を仰角の高い順に並べる。同じ仰角の並びも MALIB と揃える。
func byElevation(sats []Satellite, list []int) {
	for j := range list {
		for k := j + 1; k < len(list); k++ {
			if sats[list[j]].El < sats[list[k]].El {
				list[j], list[k] = list[k], list[j]
			}
		}
	}
}

// pair は、衛星間の差をとる2機。sat と ref は sats の添字。使わなくなった組は sat を負にする。
type pair struct {
	sat, ref int
	freq     int
	el       float64
	offset   float64 // 位相バイアスの差を整数にするために加える値(cycle)
}

// ---- 一括で決める方法 ----

// batchPairs は、周波数 f の組を作る。
func (r *Resolver) batchPairs(dst []pair, sats []Satellite, f int) []pair {
	var list []int
	for _, sys := range [...]gnss.System{gnss.GPS, gnss.Galileo, gnss.QZSS} {
		if !r.cfg.AR.Systems.Has(sys) {
			continue
		}
		list = list[:0]
		for i := range sats {
			o := &sats[i]
			if !o.Excluded && o.Sat.System() == sys && o.Valid[f] && o.El >= r.elMask() && o.Phase[f] {
				list = append(list, i)
			}
		}
		byElevation(sats, list)
		for i := 1; i < len(list); i++ {
			dst = append(dst, pair{sat: list[i], ref: list[0], freq: f})
		}
	}
	return dst
}

func (r *Resolver) batch(sats []Satellite, s *kf.State) (res Result) {
	var pairs []pair
	for f := range r.numFreq() {
		pairs = r.batchPairs(pairs, sats, f)
	}
	na := len(pairs)
	if na == 0 {
		return res
	}
	// 組に現れる状態だけを並べて、a = D'*x、Q = D'*P*D を求める。
	var keys []kf.Key
	row := map[kf.Key]int{}
	at := func(k kf.Key) int {
		i, ok := row[k]
		if !ok {
			i = len(keys)
			keys, row[k] = append(keys, k), i
		}
		return i
	}
	type element struct {
		i, j int
		h, g float64
	}
	el := make([]element, na)
	for n, p := range pairs {
		l := sats[p.sat].Lambda[p.freq]
		el[n] = element{at(sats[p.sat].Bias[p.freq]), at(sats[p.ref].Bias[p.freq]), 1 / l, -1 / l}
	}
	nk := len(keys)
	d := make([]float64, nk*na)
	a, q := make([]float64, na), make([]float64, na*na)
	for n, e := range el {
		d[e.i+n*nk], d[e.j+n*nk] = e.h, e.g
		ki, kj := keys[e.i], keys[e.j]
		a[n] = float64(e.h*s.X(ki)) + float64(e.g*s.X(kj))
		for m, c := range el {
			li, lj := keys[c.i], keys[c.j]
			q[n+m*na] = float64((float64(e.h*s.Cov(ki, li))+float64(e.g*s.Cov(kj, li)))*c.h) +
				float64((float64(e.h*s.Cov(ki, lj))+float64(e.g*s.Cov(kj, lj)))*c.g)
		}
	}
	z, err := lambda.Reduce(na, q)
	if err != nil {
		return res
	}
	w := make([]float64, na)
	mat.Mul(mat.T, mat.N, na, 1, na, 1, z, a, 0, w)
	copy(a, w)
	t := make([]float64, na*na)
	mat.Mul(mat.T, mat.N, na, na, na, 1, z, q, 0, t)
	mat.Mul(mat.N, mat.N, na, na, na, 1, t, z, 0, q)
	dz := make([]float64, nk*na)
	mat.Mul(mat.N, mat.N, nk, na, na, 1, d, z, 0, dz)

	// 比の検定に通るまで、分散の大きい先頭の組から減らす。
	var fixed, sum []float64
	ok := false
	for i := 0; i < r.cfg.AR.MaxIter && na >= minAmbiguities; i++ {
		if fixed, sum, err = lambda.Search(na, 2, a, q); err != nil || sum[0] <= 0 {
			return res
		}
		res.Threshold = r.cfg.AR.Ratio
		if k := na - minAmbiguities; k < len(batchFactor) {
			res.Threshold *= batchFactor[k]
		}
		if ok = sum[1]/sum[0] >= res.Threshold; ok {
			break
		}
		for m := 1; m < na; m++ {
			for n := 1; n < na; n++ {
				q[n-1+(m-1)*(na-1)] = q[n+m*na]
			}
		}
		na--
		a, dz, pairs = a[1:], dz[nk:], pairs[1:]
	}
	if sum != nil {
		res.Ratio = min(sum[1]/sum[0], maxRatio)
	}
	if !ok {
		return res
	}
	r.obs.Reset()
	coef := make([]kf.Coef, 0, nk)
	for n, p := range pairs {
		sats[p.sat].Fix[p.freq], sats[p.ref].Fix[p.freq] = 2, 2
		coef = coef[:0]
		for i, k := range keys {
			if h := dz[i+n*nk]; h != 0 {
				coef = append(coef, kf.Coef{Key: k, H: h})
			}
		}
		r.obs.Add(fixed[n]-a[n], constraintStd*constraintStd, coef...)
	}
	if r.filter.Update(s, &r.obs) == nil {
		res.Level = Full
	}
	return res
}

// ---- 段階的に決める方法 ----

// usable は、系 sys の組に使える衛星かどうかを返す。
func (r *Resolver) usable(o *Satellite, sys gnss.System) bool {
	return !o.Excluded && o.System == sys && r.cfg.AR.Systems.Has(o.Sat.System()) && o.Valid[0] && o.El >= r.elMask()
}

// cascadePairs は、系ごとに最も仰角の高い衛星を基準にした組を作る。
func (r *Resolver) cascadePairs(sats []Satellite) (pairs []pair) {
	var list []int
	for _, sys := range [...]gnss.System{gnss.GPS, gnss.Galileo, gnss.BeiDou, gnss.QZSS, gnss.BeiDou2} {
		ref, highest := -1, 0.0
		list = list[:0]
		for i := range sats {
			o := &sats[i]
			if !r.usable(o, sys) {
				continue
			}
			list = append(list, i)
			if o.Phase[0] && o.Phase[1] && !o.IGSO3 && o.El > highest {
				ref, highest = i, o.El
			}
		}
		if ref < 0 {
			continue
		}
		n := 0
		for _, i := range list {
			if i != ref {
				list[n] = i
				n++
			}
		}
		byElevation(sats, list[:n])
		for _, i := range list[:n] {
			pairs = append(pairs, pair{sat: i, ref: ref, el: sats[i].El})
		}
	}
	return pairs
}

// ambiguity は、決めた整数と実数の解の差による拘束。
type ambiguity struct {
	pair
	diff float64 // 整数 - 実数
	coef [4]kf.Coef
	n    int // coef の数
}

// wide は、周波数 f1 と f2 の差の整数を丸めて決める。
func wide(sats []Satellite, s *kf.State, p pair, f1, f2 int) (a ambiguity, ok bool) {
	o, ref := &sats[p.sat], &sats[p.ref]
	l1, l2 := o.Lambda[f1], o.Lambda[f2]
	k := [4]kf.Key{o.Bias[f1], o.Bias[f2], ref.Bias[f1], ref.Bias[f2]}
	if l1 == 0 || l2 == 0 || s.X(k[0]) == 0 || s.X(k[1]) == 0 || s.X(k[2]) == 0 || s.X(k[3]) == 0 {
		return a, false
	}
	b := (s.X(k[0])/l1 - s.X(k[1])/l2) - (s.X(k[2])/l1 - s.X(k[3])/l2)
	n := math.Floor(b + 0.5)
	v := s.Var(k[0])/(l1*l1) + s.Var(k[1])/(l2*l2) - float64(2*s.Cov(k[0], k[1])/(l1*l2)) +
		(s.Var(k[2])/(l1*l1) + s.Var(k[3])/(l2*l2) - float64(2*s.Cov(k[2], k[3])/(l1*l2)))
	if math.Sqrt(v) > maxStd || math.Abs(n-b) > maxFraction {
		return a, false
	}
	return ambiguity{pair: pair{sat: p.sat, ref: p.ref, freq: f2}, diff: n - b, n: 4,
		coef: [4]kf.Coef{{Key: k[0], H: 1 / l1}, {Key: k[1], H: -1 / l2}, {Key: k[2], H: -1 / l1}, {Key: k[3], H: 1 / l2}}}, true
}

// constrain は、決めた整数で状態を拘束する。
func (r *Resolver) constrain(sats []Satellite, s *kf.State, list []ambiguity, extraWide bool) error {
	r.obs.Reset()
	for i := range list {
		a := &list[i]
		std, sys := cascadeStd, sats[a.sat].System
		switch sys {
		case gnss.BeiDou2:
			std = beidouStd
		case gnss.BeiDou:
			std = beidouStd
			if gnss.BandNumber(sys, a.freq) == 5 {
				std = b2aStd
			}
		}
		if extraWide {
			switch sys {
			case gnss.GPS, gnss.BeiDou, gnss.BeiDou2:
				std = extraWideStd
			case gnss.Galileo:
				if gnss.BandNumber(sys, a.freq) == 6 {
					std = galE6Std
				}
			}
		}
		r.obs.Add(a.diff, std*std, a.coef[:a.n]...)
	}
	return r.filter.Update(s, &r.obs)
}

func (r *Resolver) cascade(sats []Satellite, s *kf.State, pos kf.Key) (res Result) {
	pairs := r.cascadePairs(sats)
	if len(pairs) == 0 {
		return res
	}
	mark := func(a *ambiguity, f int, v uint8) { sats[a.sat].Fix[f], sats[a.ref].Fix[f] = v, v }

	// 超ワイドレーン(第2と第3、第2と第4周波数)
	var list []ambiguity
	for _, p := range pairs {
		for f := 2; f < r.numFreq(); f++ {
			if a, ok := wide(sats, s, p, 1, f); ok {
				list = append(list, a)
				mark(&a, f, 1)
			}
		}
	}
	if r.constrain(sats, s, list, true) != nil {
		return res
	}
	// ワイドレーン(第1と第2周波数)。決まらない組は、この後も使わない。
	list = list[:0]
	for i, p := range pairs {
		a, ok := wide(sats, s, p, 0, 1)
		if !ok || r.numFreq() < 2 {
			pairs[i].sat = -1
			continue
		}
		list = append(list, a)
		mark(&a, 1, 1)
	}
	if len(list) == 0 || r.constrain(sats, s, list, false) != nil {
		return res
	}
	if r.keepWide {
		res.Level = WideLane
	}

	// ナローレーン
	if !(PositionStd(s, pos) < r.cfg.AR.CascadeThr[1]) {
		return res
	}
	list, res.Iterations, res.Ratio = r.narrow(sats, s, pairs)
	if len(list) == 0 {
		return res
	}
	if r.saved == nil {
		r.saved = kf.NewState(s.Size())
	}
	r.saved.CopyFrom(s)
	for i := range list {
		mark(&list[i], 0, 2)
	}
	err := r.constrain(sats, s, list, false)
	if PositionStd(s, pos) > MaxStdFix {
		for i := range list {
			mark(&list[i], 0, 0)
		}
		s.CopyFrom(r.saved)
	} else if err == nil {
		res.Level = Full
	}
	return res
}

// narrow は、第1周波数の整数を LAMBDA 法で決める。比の検定に通らなければ、衛星を1機ずつ
// 外して繰り返す。
func (r *Resolver) narrow(sats []Satellite, s *kf.State, pairs []pair) (list []ambiguity, iter int, ratio float64) {
	differs := make([]bool, len(sats)) // 2つの候補で整数が違う衛星
	for ; iter < r.cfg.AR.MaxIter; iter++ {
		list = list[:0]
		for _, p := range pairs {
			if p.sat < 0 {
				continue
			}
			o, ref := &sats[p.sat], &sats[p.ref]
			l, k0, k1 := o.Lambda[0], o.Bias[0], ref.Bias[0]
			if l == 0 || s.X(k0) == 0 || s.X(k1) == 0 {
				continue
			}
			a := ambiguity{pair: p, n: 2, coef: [4]kf.Coef{{Key: k0, H: 1 / l}, {Key: k1, H: -1 / l}}}
			a.diff = -(float64(1/l*s.X(k0)) + float64(-1/l*s.X(k1)) + p.offset)
			list = append(list, a)
		}
		na := len(list)
		if na < minAmbiguities {
			return nil, iter, ratio
		}
		a, q := make([]float64, na), make([]float64, na*na)
		for j := range list {
			c := &list[j].coef
			a[j] = -list[j].diff
			for i := j; i < na; i++ {
				b := &list[i].coef
				v := float64(b[0].H * s.Cov(b[0].Key, c[0].Key) * c[0].H)
				v += float64(b[0].H * s.Cov(b[0].Key, c[1].Key) * c[1].H)
				v += float64(b[1].H * s.Cov(b[1].Key, c[0].Key) * c[0].H)
				v += float64(b[1].H * s.Cov(b[1].Key, c[1].Key) * c[1].H)
				q[i+j*na], q[j+i*na] = v, v
			}
		}
		fixed, sum, err := lambda.Solve(na, 2, a, q)
		if err == nil && sum[0] > 0 {
			ratio = min(sum[1]/sum[0], maxRatio)
			if sum[1]/sum[0] >= r.cascadeThreshold(list, fixed, differs) {
				for i := range list {
					list[i].diff = fixed[i] - a[i]
				}
				return list, iter, ratio
			}
		}
		if !dropLowest(sats, pairs, differs) {
			return nil, r.cfg.AR.MaxIter, ratio // これ以上外せず、何度繰り返しても同じ
		}
	}
	return nil, iter, ratio
}

// cascadeThreshold は比のしきい値を返す。2つの候補で整数が違う衛星に印を付ける。
func (r *Resolver) cascadeThreshold(list []ambiguity, fixed []float64, differs []bool) float64 {
	na, same := len(list), 0
	th := r.cfg.AR.CascadeThr[0]
	if k := na - minAmbiguities; k < len(cascadeFactor) {
		th *= cascadeFactor[k]
	}
	clear(differs)
	for i := range list {
		if d := math.Abs(fixed[i] - fixed[i+na]); d < 0.001 {
			same++
		} else {
			differs[list[i].sat] = d >= 1
		}
	}
	rate := float64(same) / float64(na)
	if rate > highMatchRate {
		th *= 0.8
	}
	if rate < minMatchRate {
		th = 99.99
	}
	return th
}

// dropLowest は、印の付いた衛星のうち、仰角の最も低いものの組を外す。QZSS、BeiDou-2、
// BeiDou-3 の IGSO 衛星を先に外す。印が無ければ先頭の組を外す。外せなければ false を返す。
func dropLowest(sats []Satellite, pairs []pair, differs []bool) bool {
	drop, lowest := 0, 9999.9
	for i, p := range pairs {
		if p.sat < 0 || !differs[p.sat] {
			continue
		}
		el := p.el
		if o := &sats[p.sat]; o.System == gnss.BeiDou2 || o.System == gnss.QZSS || o.System == gnss.BeiDou && o.IGSO3 {
			el -= reducedEl
		}
		if el < lowest {
			drop, lowest = i, el
		}
	}
	if pairs[drop].sat < 0 {
		return false
	}
	pairs[drop].sat = -1
	return true
}
