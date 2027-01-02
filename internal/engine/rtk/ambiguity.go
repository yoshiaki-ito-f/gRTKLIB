package rtk

import (
	"math"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/lambda"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const (
	maxRatio = 999.9
	holdVar  = 0.001 // 決めた整数で実数の解を拘束するときの分散(cycle²)

	minPartial = 8 // 一部の衛星だけの整数を決めるときの、二重差の数の下限
)

// Fix の値。
const (
	ambFloat = 1
	ambFixed = 2
	ambHeld  = 3
)

// integer は、整数を決める位相バイアスの二重差。
type integer struct{ ref, sat kf.Key }

// resolvable は、整数を決める二重差を選ぶ。
func (s *Solver) resolvable() (list []integer) {
	ar := &s.cfg.AR
	for g := range numGroups {
		allowed := (g != group(gnss.GLONASS) || ar.Glonass) && (g != group(gnss.BeiDou) || ar.BeiDou)
		for f := range s.nsig {
			ref := kf.Key(-1)
			for i := range s.pairs {
				p := &s.pairs[i]
				sig, k := &p.track.signal[f], keyBias(p.sat, f)
				if p.group != g || !sig.Valid || s.state.X(k) == 0 {
					continue
				}
				sig.Fix = ambFloat
				if !allowed || !sig.half || sig.Lock <= 0 || sig.Slip&gnss.LLIHalfCycle != 0 || p.track.azel.El < ar.ElMask {
					continue
				}
				if sig.Fix = ambFixed; ref < 0 {
					ref = k
				} else {
					list = append(list, integer{ref, k})
				}
			}
		}
	}
	return list
}

// resolve は、位相バイアスの二重差の整数を決めて、s.fixed に解を作る。決まった数を返す。
func (s *Solver) resolve(sol *solution.Solution) int {
	sol.Ratio = 0
	ar := &s.cfg.AR
	if s.arcs != nil { // 最後にまとめて決める
		return 0
	}
	if !s.amb || ar.Mode == config.AROff || ar.Ratio < 1 {
		return 0
	}
	list := s.resolvable()
	n := len(list)
	if n == 0 {
		return 0
	}
	x := s.state
	y, qb := make([]float64, n), make([]float64, n*n)
	for j, b := range list {
		y[j] = x.X(b.ref) - x.X(b.sat)
		for i, a := range list {
			qb[i+j*n] = (x.Cov(a.ref, b.ref) - x.Cov(a.sat, b.ref)) - (x.Cov(a.ref, b.sat) - x.Cov(a.sat, b.sat))
		}
	}
	ints, ratio, ok := search(y, qb, ar.Ratio)
	sol.Ratio = float32(ratio)
	if !ok && ar.Partial {
		if list, y, qb, ints, ratio = s.partial(list, y, qb); len(list) > 0 {
			n, ok, sol.Ratio = len(list), true, float32(ratio)
		}
	}
	if !ok {
		return 0
	}
	var w mat.Work
	if mat.Inverse(qb, n, &w) != nil {
		return 0
	}
	if s.fix(list, y, ints[:n], qb); s.uncertain() {
		return 0
	}
	return n
}

// search は、二重差 y(共分散 qb)の整数を求める。比がしきい値に届かなければ、ok を false にする。
func search(y, qb []float64, threshold float64) (ints []float64, ratio float64, ok bool) {
	n := len(y)
	ints, r, err := lambda.Solve(n, 2, y, qb)
	if err != nil {
		return nil, 0, false
	}
	if r[0] > 0 {
		return ints[:n], math.Min(r[1]/r[0], maxRatio), !(r[1]/r[0] < threshold)
	}
	return ints[:n], 0, true
}

// partial は、仰角の低い衛星(pos2-nlos では質の悪い衛星)から1機ずつ外して、残りの二重差の整数を探す。決まれば、使った
// 二重差と、その値、共分散、整数、比を返す。外した衛星は、実数のままの印に戻す。
func (s *Solver) partial(list []integer, y, qb []float64) ([]integer, []float64, []float64, []float64, float64) {
	trust := map[kf.Key]float64{}
	for i := range s.pairs {
		p := &s.pairs[i]
		for f := range s.nsig {
			trust[keyBias(p.sat, f)] = s.trust(p)
		}
	}
	var steps []float64
	for _, a := range list {
		steps = append(steps, trust[a.sat])
	}
	slices.Sort(steps)
	for _, lowest := range slices.Compact(steps) {
		var use []int
		for i, a := range list {
			if trust[a.sat] > lowest {
				use = append(use, i)
			}
		}
		n := len(use)
		if n < minPartial {
			break
		}
		sub, ys, qs := make([]integer, n), make([]float64, n), make([]float64, n*n)
		for j, b := range use {
			sub[j], ys[j] = list[b], y[b]
			for i, a := range use {
				qs[i+j*n] = qb[a+b*len(list)]
			}
		}
		if ints, ratio, ok := search(ys, qs, s.cfg.AR.Ratio); ok {
			s.unmark(sub)
			return sub, ys, qs, ints, ratio
		}
	}
	return nil, nil, nil, nil, 0
}

// unmark は、list に無い信号の、整数を決めた印を消す。
func (s *Solver) unmark(list []integer) {
	used := map[kf.Key]bool{}
	for _, a := range list {
		used[a.ref], used[a.sat] = true, true
	}
	for i := range s.pairs {
		p := &s.pairs[i]
		for f := range s.nsig {
			if sig := &p.track.signal[f]; sig.Fix == ambFixed && !used[keyBias(p.sat, f)] {
				sig.Fix = ambFloat
			}
		}
	}
}

// fix は、実数の解に、整数 ints を条件として与えた解を s.fixed に作る。qi は二重差の共分散の逆行列。
func (s *Solver) fix(list []integer, y, ints, qi []float64) {
	n, x := len(list), s.fixed
	x.CopyFrom(s.state)
	var keys []kf.Key // 位相バイアスのほかの状態
	for _, k := range x.Keys() {
		if k < keyPhase {
			keys = append(keys, k)
		}
	}
	m := len(keys)
	diff, db := make([]float64, n), make([]float64, n)
	for i := range diff {
		diff[i] = y[i] - ints[i]
	}
	qab, gain := make([]float64, m*n), make([]float64, m*n)
	for j, b := range list {
		for i, k := range keys {
			qab[i+j*m] = s.state.Cov(k, b.ref) - s.state.Cov(k, b.sat)
		}
	}
	mat.Mul(mat.N, mat.N, n, 1, n, 1, qi, diff, 0, db)
	dx := make([]float64, m)
	mat.Mul(mat.N, mat.N, m, 1, n, 1, qab, db, 0, dx)
	mat.Mul(mat.N, mat.N, m, n, n, 1, qab, qi, 0, gain)
	dp := make([]float64, m*m)
	mat.Mul(mat.N, mat.T, m, m, n, 1, gain, qab, 0, dp)
	for i, a := range keys {
		x.Set(a, x.X(a)-dx[i])
		for j, b := range keys {
			x.AddCov(a, b, -dp[i+j*m])
		}
	}
	for i, b := range list {
		x.Set(b.sat, x.X(b.ref)-ints[i])
	}
}

// hold は、決めた整数で実数の解を拘束する。
func (s *Solver) hold() {
	o := &s.dd.obs
	o.Reset()
	for g := range numGroups {
		for f := range s.nsig {
			ref := kf.Key(-1)
			for i := range s.pairs {
				p := &s.pairs[i]
				sig := &p.track.signal[f]
				if p.group != g || sig.Fix != ambFixed || p.track.azel.El < s.cfg.AR.ElMaskHold {
					continue
				}
				sig.Fix = ambHeld
				k := keyBias(p.sat, f)
				if ref < 0 {
					ref = k
					continue
				}
				v := (s.fixed.X(ref) - s.fixed.X(k)) - (s.state.X(ref) - s.state.X(k))
				o.Add(v, holdVar, kf.Coef{Key: ref, H: 1}, kf.Coef{Key: k, H: -1})
			}
		}
	}
	if o.Len() > 0 {
		_ = s.filter.Update(s.state, o) // 失敗したときは、拘束しないまま続ける
	}
}
