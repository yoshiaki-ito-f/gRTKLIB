// Package arcs は、スタティックの区間全体の位相バイアスを残しておき、最後に整数を1組に決めて、
// 座標を解き直す(pos2-arsession)。電離層フリー結合だけを扱う。
//
// エポックごとの整数の決定では、最後の座標に効くのは、最後のエポックで見えている衛星の整数だけに
// なる。ここでは、観測の途切れた弧の位相バイアスも、共分散ごと状態に残して、整数を決める。
package arcs

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const (
	// MaxStored は、残しておく弧の数の上限。
	MaxStored = 2000
	// MaxWideStd は、平均したワイドレーンの、衛星間の差の標準偏差の上限(cycle)。
	MaxWideStd = 0.30
	// MaxWideFraction は、その、整数との差の上限(cycle)。
	MaxWideFraction = 0.25

	wideStd = 0.7 // 天頂の衛星の、1エポックの Melbourne-Wübbena 結合の標準偏差(cycle)

	minDuration   = 570.0 // 使う弧の長さの下限(s)。30秒値なら20エポック
	minFixed      = 4     // 解き直した座標を使うのに要る整数の数
	maxStd        = 0.10  // 決める整数の標準偏差の上限(cycle)
	maxFraction   = 0.20  // 整数との差の上限(cycle)
	constraintStd = 0.01  // 決めた整数による拘束の標準偏差(cycle)
	maxPosStd     = 0.15  // 固定解とみなす位置の標準偏差の上限(m)
)

// Mean は、Melbourne-Wübbena 結合による、ワイドレーンのアンビギュイティの平均。
type Mean struct {
	Value, weight float64 // 平均(cycle)と、重みの和
	last          gtime.Time
}

// Add は、仰角 el(rad)の衛星の、時刻 t の値 v(cycle)を加える。同じ時刻の値は1度だけ加える。
func (m *Mean) Add(t gtime.Time, v, el float64) {
	if m.last == t {
		return
	}
	s := math.Sin(el)
	m.weight += s * s
	m.Value += s * s / m.weight * (v - m.Value)
	m.last = t
}

// Std は、平均の標準偏差(cycle)を返す。平均が無ければ 0。
func (m *Mean) Std() float64 {
	if m.weight == 0 {
		return 0
	}
	return wideStd / math.Sqrt(m.weight)
}

// Wide は、平均の差 w(標準偏差は a と b の合成)に最も近い整数を返す。決められなければ ok は false。
func Wide(w, a, b float64) (n float64, ok bool) {
	n = math.Floor(w + 0.5)
	return n, a > 0 && b > 0 && math.Hypot(a, b) <= MaxWideStd && math.Abs(w-n) <= MaxWideFraction
}

// NarrowLane は、ナローレーンの波長 ln(m)と、ワイドレーンの整数が nw のときに、電離層フリー結合の
// 位相バイアスの差(ln を単位とする)を整数にするために加える値(cycle)を返す。
//
// 位相バイアスの差は ln*N1 + f2²/(f1²-f2²)*l2*nw で、第2項を引くと、N1 だけが残る。
func NarrowLane(l1, l2, nw float64) (ln, offset float64) {
	ln = l1 * l2 / (l1 + l2)
	return ln, -float64(l1*l1) / (float64(l2*l2) - float64(l1*l1)) * l2 * nw / ln
}

// Arc は、1つの衛星の、サイクルスリップの無い一続きの観測。
type Arc struct {
	Group    int        // 差をとれる衛星の組(衛星系)。負なら整数を決めない
	Lambda   [2]float64 // 2つの周波数の波長(m)
	Wide     Mean
	Duration float64 // 観測のあった時間の合計(s)

	key kf.Key
}

// Store は、終わった弧を残す。
type Store struct {
	base kf.Key // 状態の番号の先頭
	arcs []Arc
}

// NewStore は、状態の番号 base から MaxStored 個を使う Store を作る。
func NewStore(base kf.Key) *Store { return &Store{base: base} }

// End は、弧 a が終わったので、その位相バイアス k を、残す場所に移す。短い弧は捨てる。
func (r *Store) End(s *kf.State, k kf.Key, a Arc) {
	if s.X(k) == 0 || a.Duration < minDuration || len(r.arcs) >= MaxStored {
		s.Drop(k)
		return
	}
	a.key = r.base + kf.Key(len(r.arcs))
	s.Rename(k, a.key)
	r.arcs = append(r.arcs, a)
}

// Shift は、全衛星に共通の位相バイアスの変化 d(m)を、残した弧にも加える。
func (r *Store) Shift(s *kf.State, d float64) {
	for i := range r.arcs {
		if k := r.arcs[i].key; s.X(k) != 0 {
			s.Set(k, s.X(k)+d)
		}
	}
}

// Active は、まだ続いている弧。
type Active struct {
	Arc
	Bias kf.Key
}

// Result は、区間全体の整数を決めた結果。
type Result struct {
	Fixed, Total int // 決めた整数の数と、決められる数の上限
}

// Resolve は、残した弧と、続いている弧 now の整数を決めて、sol の位置を解き直す。s は変えない。
// 決まった整数が足りなければ、sol を変えずに false を返す。
func (r *Store) Resolve(s *kf.State, pos kf.Key, now []Active, sol *solution.Solution) (res Result, ok bool) {
	var list []Arc
	use := func(a Arc) {
		if s.X(a.key) != 0 && a.Duration >= minDuration && a.Group >= 0 && a.Wide.Std() > 0 {
			list = append(list, a)
		}
	}
	for _, a := range r.arcs {
		use(a)
	}
	for _, a := range now {
		a.key = a.Bias
		use(a.Arc)
	}
	p := newProblem(s, pos, list)
	res.Fixed = p.solve()
	type group struct {
		sys    int
		lambda [2]float64
	}
	groups := map[group]bool{}
	for i := range list {
		groups[group{list[i].Group, list[i].Lambda}] = true
	}
	res.Total = len(list) - len(groups)
	at := func(i, j int) float64 { return p.p[i+j*p.n] }
	if res.Fixed < minFixed || !(math.Sqrt(at(0, 0)+at(1, 1)+at(2, 2)) <= maxPosStd) {
		return res, false
	}
	copy(sol.Pos[:], p.x)
	sol.PosCov = solution.Cov{float32(at(0, 0)), float32(at(1, 1)), float32(at(2, 2)), float32(at(1, 0)), float32(at(1, 2)), float32(at(2, 0))}
	sol.Status, sol.Ratio = solution.Fix, 0
	return res, true
}

// problem は、位置と、弧ごとの位相バイアスだけを取り出した推定値と共分散。
type problem struct {
	arcs []Arc
	n    int
	x, p []float64
}

func newProblem(s *kf.State, pos kf.Key, list []Arc) *problem {
	keys := []kf.Key{pos, pos + 1, pos + 2}
	for i := range list {
		keys = append(keys, list[i].key)
	}
	n := len(keys)
	p := &problem{arcs: list, n: n, x: make([]float64, n), p: make([]float64, n*n)}
	for i, a := range keys {
		p.x[i] = s.X(a)
		for j, b := range keys {
			p.p[i+j*n] = (s.Cov(a, b) + s.Cov(b, a)) / 2
		}
	}
	return p
}

// candidate は、整数にする2つの弧の差。
type candidate struct {
	a, b       int
	ln, offset float64
}

// solve は、標準偏差の小さい差から順に整数に丸めて拘束し、決めた数を返す。1つ決めるたびに残りの
// 標準偏差が小さくなる。すでに決めた整数の和で表せる差は、調べない。
func (p *problem) solve() (fixed int) {
	var list []candidate
	for a := range p.arcs {
		for b := range a {
			x, y := &p.arcs[a], &p.arcs[b]
			if x.Group != y.Group || x.Lambda != y.Lambda {
				continue
			}
			if nw, ok := Wide(x.Wide.Value-y.Wide.Value, x.Wide.Std(), y.Wide.Std()); ok {
				ln, offset := NarrowLane(x.Lambda[0], x.Lambda[1], nw)
				list = append(list, candidate{a, b, ln, offset})
			}
		}
	}
	linked := make([]int, len(p.arcs)) // 整数でつながった弧に、同じ番号を付ける
	for i := range linked {
		linked[i] = i
	}
	gain := make([]float64, p.n)
	for {
		best, least := -1, maxStd*maxStd
		n := 0
		for _, c := range list {
			if linked[c.a] == linked[c.b] {
				continue
			}
			list[n] = c
			i, j := c.a+3, c.b+3
			if v := (p.p[i+i*p.n] + p.p[j+j*p.n] - 2*p.p[i+j*p.n]) / (c.ln * c.ln); v < least {
				best, least = n, v
			}
			n++
		}
		if list = list[:n]; best < 0 {
			return fixed
		}
		c := list[best]
		i, j := c.a+3, c.b+3
		v := (p.x[i]-p.x[j])/c.ln + c.offset
		d := math.Floor(v+0.5) - v
		if math.Abs(d) > maxFraction { // この差は使わない
			list = append(list[:best], list[best+1:]...)
			continue
		}
		p.constrain(i, j, c.ln, d, math.Max(least, 0)+constraintStd*constraintStd, gain)
		from, to := linked[c.a], linked[c.b]
		for k := range linked {
			if linked[k] == from {
				linked[k] = to
			}
		}
		fixed++
	}
}

// constrain は、状態 i と j の差が d(cycle)だけ変わるように、全体を直す。q は差の分散(cycle²)。
func (p *problem) constrain(i, j int, ln, d, q float64, gain []float64) {
	for k := range gain {
		gain[k] = (p.p[k+i*p.n] - p.p[k+j*p.n]) / ln
	}
	for k := range p.x {
		p.x[k] += gain[k] / q * d
	}
	for c := range gain {
		for r := range gain {
			p.p[r+c*p.n] -= gain[r] * gain[c] / q
		}
	}
}
