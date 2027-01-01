package kf

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

// Coef は計画行列の1要素。
type Coef struct {
	Key Key
	H   float64
}

// Obs は観測更新1回ぶんの入力。観測ごとに 0 でない計画行列の要素だけを持つ。
// Reset で使い回すと確保が起きない。
type Obs struct {
	coef []Coef
	end  []int // 観測 i の要素は coef[end[i-1]:end[i]]
	v    []float64
	r    []float64
}

// Reset は中身を空にする。
func (o *Obs) Reset() { o.coef, o.end, o.v, o.r = o.coef[:0], o.end[:0], o.v[:0], o.r[:0] }

// Len は観測数を返す。
func (o *Obs) Len() int { return len(o.v) }

// Add は残差 v、分散 r の観測を1つ加える。h に同じ番号が重複してはならない。
// h の中身は写し取り、番号の昇順に並べる。足し合わせる順序を MALIB と揃えるためである。
func (o *Obs) Add(v, r float64, h ...Coef) {
	lo := len(o.coef)
	o.coef = append(o.coef, h...)
	for i := lo + 1; i < len(o.coef); i++ { // ほとんどの場合、すでに昇順
		for j := i; j > lo && o.coef[j].Key < o.coef[j-1].Key; j-- {
			o.coef[j], o.coef[j-1] = o.coef[j-1], o.coef[j]
		}
	}
	o.end = append(o.end, len(o.coef))
	o.v = append(o.v, v)
	o.r = append(o.r, r)
}

func (o *Obs) row(i int) []Coef {
	lo := 0
	if i > 0 {
		lo = o.end[i-1]
	}
	return o.coef[lo:o.end[i]]
}

// Filter は観測更新の作業領域を持つ。ゼロ値で使える。並行に使ってはならない。
type Filter struct {
	idx     []int32 // 有効な状態の行番号
	act     []int32 // 行番号から有効な状態の中の番号。無効は -1
	f, q, k []float64
	a, p, x []float64
	h       []hcoef
	hend    []int
	rows    []hcoef // 状態ごとに並べ替えた計画行列
	rend    []int
	inv     mat.Work

	// Stable を真にすると、P = A*P*A' + K*R*K' (A = I-K*H')で共分散を更新し、対称に保つ。
	// 観測に比べて初期分散がとても大きいときの、桁落ちを防ぐ。
	Stable bool
	w, g   []float64
}

type hcoef struct {
	i int32
	h float64
}

func grow(p *[]float64, n int) []float64 {
	if cap(*p) < n {
		*p = make([]float64, n+n/4)
	}
	*p = (*p)[:n]
	return *p
}

// Update は観測更新を行い、s を書き換える。
//
//	K = P*H*(H'*P*H+R)^-1, x = x+K*v, P = (I-K*H')*P
//
// 値が 0 か分散が 0 以下の状態は更新しない。それらに掛かる計画行列の要素も
// 使わない。観測誤差の共分散 R は対角行列に限る(MALIB の PPP と同じ)。
// RTK の二重差は UpdateCov を使う。失敗したときは s を変えない。
func (f *Filter) Update(s *State, o *Obs) error { return f.UpdateCov(s, o, nil) }

// UpdateCov は、観測誤差の共分散行列 cov(m×m、列優先)を使う Update。
// cov が nil なら Obs に渡した分散を対角に置く。
func (f *Filter) UpdateCov(s *State, o *Obs, cov []float64) error {
	n0, m := len(s.keys), o.Len()

	// 有効な状態を選ぶ。
	f.idx = f.idx[:0]
	if cap(f.act) < n0 {
		f.act = make([]int32, n0+n0/4)
	}
	act := f.act[:n0]
	for i := 0; i < n0; i++ {
		act[i] = -1
		if s.x[i] != 0 && s.p[i+i*s.ld] > 0 {
			act[i] = int32(len(f.idx))
			f.idx = append(f.idx, int32(i))
		}
	}
	n := len(f.idx)
	if m == 0 || n == 0 {
		return nil
	}

	// 計画行列を行番号に直す。0 と無効な状態は落とす。
	f.h, f.hend = f.h[:0], f.hend[:0]
	if cap(f.rend) < n+1 {
		f.rend = make([]int, n+1+n/4)
	}
	rend := f.rend[:n+1]
	clear(rend)
	for j := 0; j < m; j++ {
		for _, c := range o.row(j) {
			if c.H == 0 {
				continue
			}
			if r := s.pos[c.Key]; r >= 0 && act[r] >= 0 {
				f.h = append(f.h, hcoef{act[r], c.H})
				rend[act[r]+1]++
			}
		}
		f.hend = append(f.hend, len(f.h))
	}
	for i := 0; i < n; i++ {
		rend[i+1] += rend[i]
	}
	if cap(f.rows) < len(f.h) {
		f.rows = make([]hcoef, len(f.h)+len(f.h)/4)
	}
	rows := f.rows[:len(f.h)]
	fill := grow(&f.a, n) // 一時的に書き込み位置として使う
	clear(fill)
	for j, lo := 0, 0; j < m; j++ {
		for _, c := range f.h[lo:f.hend[j]] {
			rows[rend[c.i]+int(fill[c.i])] = hcoef{int32(j), c.h}
			fill[c.i]++
		}
		lo = f.hend[j]
	}

	// P を詰めた形で用意する。全状態が有効なら列だけを写す。
	p := grow(&f.p, n*n)
	if n == n0 {
		for j := 0; j < n; j++ {
			copy(p[j*n:][:n], s.p[j*s.ld:][:n])
		}
	} else {
		for j, cj := range f.idx {
			src, dst := s.p[int(cj)*s.ld:][:n0], p[j*n:][:n]
			for i, ri := range f.idx {
				dst[i] = src[ri]
			}
		}
	}

	// F = P*H
	pf := grow(&f.f, n*m)
	clear(pf)
	for j, lo := 0, 0; j < m; j++ {
		col := pf[j*n:][:n]
		for _, c := range f.h[lo:f.hend[j]] {
			pc, h := p[int(c.i)*n:][:n], c.h
			for i := range col {
				col[i] += float64(pc[i] * h)
			}
		}
		lo = f.hend[j]
	}
	// Q = H'*F + R
	q := grow(&f.q, m*m)
	for j := 0; j < m; j++ {
		col := pf[j*n:][:n]
		for i, lo := 0, 0; i < m; i++ {
			d := 0.0
			for _, c := range f.h[lo:f.hend[i]] {
				d += float64(c.h * col[c.i])
			}
			lo = f.hend[i]
			if cov != nil {
				d += cov[i+j*m]
			} else if i == j {
				d += o.r[i]
			}
			q[i+j*m] = d
		}
	}
	if err := mat.Inverse(q, m, &f.inv); err != nil {
		return err
	}
	// K = F*Q^-1
	k := grow(&f.k, n*m)
	mat.Mul(mat.N, mat.N, n, m, m, 1, pf, q, 0, k)

	// x = x + K*v。MALIB と同じく、積和を求めてから x を足す。
	x := grow(&f.x, n)
	mat.Mul(mat.N, mat.N, n, 1, m, 1, k, o.v, 0, x)

	// A = I - K*H'
	a := grow(&f.a, n*n)
	clear(a)
	for j := 0; j < n; j++ {
		col := a[j*n:][:n]
		for _, c := range rows[rend[j]:rend[j+1]] {
			kc, h := k[int(c.i)*n:][:n], c.h
			for i := range col {
				col[i] += float64(kc[i] * h)
			}
		}
		for i := range col {
			col[i] = -col[i]
		}
		col[j] += 1
	}

	if f.Stable {
		f.stable(s, o, cov, a, p, k, x)
		return nil
	}

	// P = A*P
	if n == n0 {
		for j := 0; j < n; j++ {
			mat.Mul(mat.N, mat.N, n, 1, n, 1, a, p[j*n:][:n], 0, s.p[j*s.ld:][:n])
			s.x[j] = x[j] + s.x[j]
		}
		return nil
	}
	pp := grow(&f.f, n) // F はもう使わない
	for j, cj := range f.idx {
		mat.Mul(mat.N, mat.N, n, 1, n, 1, a, p[j*n:][:n], 0, pp)
		dst := s.p[int(cj)*s.ld:][:n0]
		for i, ri := range f.idx {
			dst[ri] = pp[i]
		}
		s.x[cj] = x[j] + s.x[cj]
	}
	return nil
}

// Hash は有効な状態の値と共分散を要約した値を返す。再現性の確認に使う。
func (s *State) Hash() uint64 {
	h := uint64(1469598103934665603)
	n := len(s.keys)
	for j := 0; j < n; j++ {
		if !s.active(j) {
			continue
		}
		for i := 0; i < n; i++ {
			if s.active(i) {
				h = (h ^ math.Float64bits(s.p[i+j*s.ld]+0)) * 1099511628211
			}
		}
	}
	return h
}

func (s *State) active(i int) bool { return s.x[i] != 0 && s.p[i+i*s.ld] > 0 }

// stable は、Stable のときの共分散の更新と、状態 x = x + K*v を行う。A*P*A' + K*R*K' を
// A*P - (A*P*H - K*R)*K' と書き直すと、H が疎なので計算が少ない。括弧の中は、丸め誤差が無ければ 0。
func (f *Filter) stable(s *State, o *Obs, cov, a, p, k, dx []float64) {
	n, m := len(f.idx), o.Len()
	ap, w := grow(&f.w, n*n), grow(&f.g, n*m)
	mat.Mul(mat.N, mat.N, n, n, n, 1, a, p, 0, ap)
	if cov != nil {
		mat.Mul(mat.N, mat.N, n, m, m, 1, k, cov, 0, w)
	} else {
		for j, r := range o.r {
			for i := range n {
				w[i+j*n] = k[i+j*n] * r
			}
		}
	}
	lo := 0
	for j := range m {
		col := w[j*n:][:n]
		for _, c := range f.h[lo:f.hend[j]] {
			for i, v := range ap[int(c.i)*n:][:n] {
				col[i] -= float64(v * c.h)
			}
		}
		lo = f.hend[j]
	}
	mat.Mul(mat.N, mat.T, n, n, m, 1, w, k, 1, ap)
	for j, cj := range f.idx {
		for i, ri := range f.idx[:j+1] {
			v := (ap[i+j*n] + ap[j+i*n]) / 2
			s.p[int(ri)+int(cj)*s.ld], s.p[int(cj)+int(ri)*s.ld] = v, v
		}
		s.x[cj] = dx[j] + s.x[cj]
	}
}
