package navstore

import (
	"math"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// OrbitPoint は、精密暦の1つの時刻の1衛星の値。値がなければ 0。
type OrbitPoint struct {
	Pos      [3]float64 // m
	Clock    float64    // s
	PosStd   [3]float32 // m
	ClockStd float32    // s
}

// PreciseOrbit は、精密暦(SP3)の1つの時刻の値。
type PreciseOrbit struct {
	Time gtime.Time
	Sat  [gnss.MaxSat + 1]OrbitPoint
}

// PreciseClock は、精密時計(RINEX CLK)の1つの時刻の値。
type PreciseClock struct {
	Time  gtime.Time
	Bias  [gnss.MaxSat + 1]float64 // s。0 は値なし
	Sigma [gnss.MaxSat + 1]float32 // s
}

// Precise は、精密暦と精密時計。どちらも時刻順に並べる。
type Precise struct {
	Orbits []PreciseOrbit
	Clocks []PreciseClock
}

// Sort は、時刻順に並べ、同じ時刻の値を1つにまとめる。同じ衛星の値が重なれば、
// 後から加えたものを使う。
func (p *Precise) Sort() {
	p.Orbits = merge(p.Orbits, func(o *PreciseOrbit) gtime.Time { return o.Time }, func(dst, src *PreciseOrbit) {
		for i := range src.Sat {
			if v := &src.Sat[i]; v.Pos != [3]float64{} || v.Clock != 0 {
				dst.Sat[i] = *v
			}
		}
	})
	p.Clocks = merge(p.Clocks, func(c *PreciseClock) gtime.Time { return c.Time }, func(dst, src *PreciseClock) {
		for i, v := range src.Bias {
			if v != 0 {
				dst.Bias[i], dst.Sigma[i] = v, src.Sigma[i]
			}
		}
	})
}

// merge は、v を時刻順に並べ、同じ時刻のものを join でまとめる。
func merge[T any](v []T, time func(*T) gtime.Time, join func(dst, src *T)) []T {
	if len(v) == 0 {
		return v
	}
	// 1つの要素が大きいので、番号を並べ替えてから1回だけ写す。
	order := make([]int, len(v))
	for i := range order {
		order[i] = i
	}
	slices.SortStableFunc(order, func(a, b int) int {
		switch d := time(&v[a]).Sub(time(&v[b])); {
		case d < -1e-9:
			return -1
		case d > 1e-9:
			return 1
		}
		return 0
	})
	out := make([]T, 0, len(v))
	for _, i := range order {
		if n := len(out); n > 0 && math.Abs(time(&out[n-1]).Sub(time(&v[i]))) < 1e-9 {
			join(&out[n-1], &v[i])
		} else {
			out = append(out, v[i])
		}
	}
	return out
}
