package rtk

import (
	"math"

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
	ints, r, err := lambda.Solve(n, 2, y, qb)
	if err != nil {
		return 0
	}
	if r[0] > 0 {
		sol.Ratio = float32(math.Min(r[1]/r[0], maxRatio))
		if r[1]/r[0] < ar.Ratio {
			return 0
		}
	}
	var w mat.Work
	if mat.Inverse(qb, n, &w) != nil {
		return 0
	}
	s.fix(list, y, ints[:n], qb)
	return n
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
