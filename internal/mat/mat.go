// Package mat は列優先の密行列を扱う小さな計算核を提供する。
//
// 要素 (i,j) は a[i+j*n] に置く。各要素の積和の順序は MALIB(RTKLIB)の
// matmul、matinv と同じで、同じ入力に対してビット単位で同じ結果になる。
// ループの並びだけを、列方向に連続してメモリを読む形に変えている。
//
// 積は float64() で明示的に丸める。Go の仕様では明示的な変換が FMA への
// 融合を禁じるため、amd64 と arm64 で同じ結果になる。
package mat

import (
	"errors"
	"math"
)

// ErrSingular は行列が特異で逆行列を求められないことを示す。
var ErrSingular = errors.New("mat: singular matrix")

// Trans は Mul に渡す行列を転置するかどうかを表す。
type Trans bool

const (
	N Trans = false // 転置しない
	T Trans = true  // 転置する
)

// Dot は内積を返す。MALIB と同じく末尾の要素から足す。
func Dot(a, b []float64) float64 {
	c := 0.0
	for i := len(a) - 1; i >= 0; i-- {
		c += float64(a[i] * b[i])
	}
	return c
}

// Norm はユークリッドノルムを返す。
func Norm(a []float64) float64 { return math.Sqrt(Dot(a, a)) }

// Cross3 は3次元ベクトルの外積を返す。
func Cross3(a, b [3]float64) [3]float64 {
	return [3]float64{
		float64(a[1]*b[2]) - float64(a[2]*b[1]),
		float64(a[2]*b[0]) - float64(a[0]*b[2]),
		float64(a[0]*b[1]) - float64(a[1]*b[0]),
	}
}

// Normalize3 は単位ベクトルを返す。長さが0なら ok は false になる。
func Normalize3(a [3]float64) (u [3]float64, ok bool) {
	r := Norm(a[:])
	if r <= 0 {
		return u, false
	}
	return [3]float64{a[0] / r, a[1] / r, a[2] / r}, true
}

// Eye は n 次の単位行列を返す。
func Eye(n int) []float64 {
	a := make([]float64, n*n)
	for i := 0; i < n; i++ {
		a[i+i*n] = 1
	}
	return a
}

// Mul は C = alpha*op(A)*op(B) + beta*C を計算する。
// op(A) は n×m、op(B) は m×k、C は n×k。beta が 0 のとき C の元の値は読まない。
// c は a、b と重なってはならない。
func Mul(ta, tb Trans, n, k, m int, alpha float64, a, b []float64, beta float64, c []float64) {
	if n <= 0 || k <= 0 {
		return
	}
	if alpha == 1 && beta == 0 && ta == N {
		for j := 0; j < k; j++ {
			cj := c[j*n : j*n+n]
			clear(cj)
			if tb == N {
				addColumns(cj, a, n, b[j*m:j*m+m])
			} else {
				for x := 0; x < m; x++ {
					axpy(cj, a[x*n:x*n+n], b[j+x*k])
				}
			}
		}
		return
	}
	for j := 0; j < k; j++ {
		for i := 0; i < n; i++ {
			ai, as := i, n
			if ta == T {
				ai, as = i*m, 1
			}
			bi, bs := j*m, 1
			if tb == T {
				bi, bs = j, k
			}
			d := 0.0
			for x := 0; x < m; x++ {
				d += float64(a[ai+x*as] * b[bi+x*bs])
			}
			if beta == 0 {
				c[i+j*n] = float64(alpha * d)
			} else {
				c[i+j*n] = float64(alpha*d) + float64(beta*c[i+j*n])
			}
		}
	}
}

// axpy は y += a*x を計算する。
func axpy(y, x []float64, a float64) {
	x = x[:len(y)]
	for i := range y {
		y[i] += float64(x[i] * a)
	}
}

// addColumns は y += A*b を、列の番号順に足して計算する。A は n×len(b)。
func addColumns(y, a []float64, n int, b []float64) {
	x := 0
	for ; x+4 <= len(b); x += 4 {
		a0 := a[(x+0)*n:][:n]
		a1 := a[(x+1)*n:][:n]
		a2 := a[(x+2)*n:][:n]
		a3 := a[(x+3)*n:][:n]
		b0, b1, b2, b3 := b[x], b[x+1], b[x+2], b[x+3]
		yy := y[:n]
		for i := range yy {
			yy[i] = yy[i] + float64(a0[i]*b0) + float64(a1[i]*b1) + float64(a2[i]*b2) + float64(a3[i]*b3)
		}
	}
	for ; x < len(b); x++ {
		axpy(y[:n], a[x*n:][:n], b[x])
	}
}

// Work は Inverse の作業領域。使い回すと確保が起きない。ゼロ値で使える。
type Work struct {
	lu, vv, col []float64
	ip          []int
}

func grow(p *[]float64, n int) []float64 {
	if cap(*p) < n {
		*p = make([]float64, n+n/4)
	}
	*p = (*p)[:n]
	return *p
}

// Inverse は a を逆行列で置き換える。特異なら ErrSingular を返し、a は変えない。
//
// 部分軸選択付きの Crout 分解で、MALIB の ludcmp、lubksb と同じ順序で計算する。
func Inverse(a []float64, n int, w *Work) error {
	if n <= 0 {
		return nil
	}
	if w == nil {
		w = new(Work)
	}
	lu := grow(&w.lu, n*n)
	vv := grow(&w.vv, n)
	if cap(w.ip) < n {
		w.ip = make([]int, n+n/4)
	}
	ip := w.ip[:n]
	copy(lu, a[:n*n])

	// 各行の最大値。
	clear(vv)
	for j := 0; j < n; j++ {
		col := lu[j*n:][:n]
		for i, v := range col {
			if t := math.Abs(v); t > vv[i] {
				vv[i] = t
			}
		}
	}
	for i, big := range vv {
		if !(big > 0) {
			return ErrSingular
		}
		vv[i] = 1 / big
	}
	for j := 0; j < n; j++ {
		cj := lu[j*n:][:n]
		// 上三角と下三角の更新。列 k を順に引くので、各要素の引き算の順序は
		// C の内積形式と同じになる。
		k := 0
		for ; k+4 <= j; k += 4 {
			c0 := lu[(k+0)*n:][:n]
			c1 := lu[(k+1)*n:][:n]
			c2 := lu[(k+2)*n:][:n]
			c3 := lu[(k+3)*n:][:n]
			f0 := cj[k]
			cj[k+1] -= float64(c0[k+1] * f0)
			f1 := cj[k+1]
			cj[k+2] = cj[k+2] - float64(c0[k+2]*f0) - float64(c1[k+2]*f1)
			f2 := cj[k+2]
			cj[k+3] = cj[k+3] - float64(c0[k+3]*f0) - float64(c1[k+3]*f1) - float64(c2[k+3]*f2)
			f3 := cj[k+3]
			t := cj[k+4:]
			c0, c1, c2, c3 = c0[k+4:][:len(t)], c1[k+4:][:len(t)], c2[k+4:][:len(t)], c3[k+4:][:len(t)]
			for i := range t {
				t[i] = t[i] - float64(c0[i]*f0) - float64(c1[i]*f1) - float64(c2[i]*f2) - float64(c3[i]*f3)
			}
		}
		for ; k < j; k++ {
			ck, f := lu[k*n:][:n], cj[k]
			for i := k + 1; i < n; i++ {
				cj[i] -= float64(ck[i] * f)
			}
		}
		big, imax := 0.0, j
		for i := j; i < n; i++ {
			if t := float64(vv[i] * math.Abs(cj[i])); t >= big {
				big, imax = t, i
			}
		}
		if j != imax {
			for k := 0; k < n; k++ {
				lu[imax+k*n], lu[j+k*n] = lu[j+k*n], lu[imax+k*n]
			}
			vv[imax] = vv[j]
		}
		ip[j] = imax
		if cj[j] == 0 {
			return ErrSingular
		}
		if j != n-1 {
			t := 1 / cj[j]
			for i := j + 1; i < n; i++ {
				cj[i] = float64(cj[i] * t)
			}
		}
	}

	// 逆行列を転置した形で解く。b の行 i が右辺すべての第 i 成分になるので、
	// 前進・後退代入が連続アクセスになり、足す順序も C と同じになる。
	b := grow(&w.col, n*n)
	clear(b)
	for i := 0; i < n; i++ {
		b[i+i*n] = 1
	}
	for i := 0; i < n; i++ {
		if p := ip[i]; p != i {
			ri, rp := b[i*n:][:n], b[p*n:][:n]
			for c := range ri {
				ri[c], rp[c] = rp[c], ri[c]
			}
		}
	}
	for i := 1; i < n; i++ {
		subRows(b, lu, n, i, 0, i)
	}
	for i := n - 1; i >= 0; i-- {
		subRows(b, lu, n, i, i+1, n)
		d := lu[i+i*n]
		bi := b[i*n:][:n]
		for c := range bi {
			bi[c] /= d
		}
	}
	// 転置して戻す。
	const bs = 16
	for jj := 0; jj < n; jj += bs {
		for ii := 0; ii < n; ii += bs {
			for j := jj; j < min(jj+bs, n); j++ {
				for i := ii; i < min(ii+bs, n); i++ {
					a[i+j*n] = b[j+i*n]
				}
			}
		}
	}
	return nil
}

// subRows は b の行 i から、lu(i,j)*b の行 j を j=lo..hi-1 の順に引く。
func subRows(b, lu []float64, n, i, lo, hi int) {
	bi := b[i*n:][:n]
	j := lo
	for ; j+4 <= hi; j += 4 {
		b0 := b[(j+0)*n:][:n]
		b1 := b[(j+1)*n:][:n]
		b2 := b[(j+2)*n:][:n]
		b3 := b[(j+3)*n:][:n]
		l0, l1, l2, l3 := lu[i+(j+0)*n], lu[i+(j+1)*n], lu[i+(j+2)*n], lu[i+(j+3)*n]
		for c := range bi {
			bi[c] = bi[c] - float64(b0[c]*l0) - float64(b1[c]*l1) - float64(b2[c]*l2) - float64(b3[c]*l3)
		}
	}
	for ; j < hi; j++ {
		bj, l := b[j*n:][:n], lu[i+j*n]
		for c := range bi {
			bi[c] -= float64(bj[c] * l)
		}
	}
}

// Solve は op(A)*X = Y を解く。A は n×n、Y と X は n×m。
func Solve(ta Trans, a, y []float64, n, m int, x []float64) error {
	b := append([]float64(nil), a[:n*n]...)
	if err := Inverse(b, n, nil); err != nil {
		return err
	}
	Mul(ta, N, n, m, n, 1, b, y, 0, x)
	return nil
}

// ErrUnderdetermined は観測数が未知数より少ないことを示す。
var ErrUnderdetermined = errors.New("mat: fewer measurements than parameters")

// LeastSquares は正規方程式で最小二乗解 x と共分散 q を求める。
// a は計画行列の転置(n×m)、y は観測(m)。重みは呼び出し側で掛けておく。
func LeastSquares(a, y []float64, n, m int, x, q []float64) error {
	if m < n {
		return ErrUnderdetermined
	}
	ay := make([]float64, n)
	Mul(N, N, n, 1, m, 1, a, y, 0, ay)
	Mul(N, T, n, n, m, 1, a, a, 0, q)
	if err := Inverse(q, n, nil); err != nil {
		return err
	}
	Mul(N, N, n, 1, n, 1, q, ay, 0, x)
	return nil
}

// Smooth は前向き解 (xf,qf) と後ろ向き解 (xb,qb) を固定区間で結合する。
func Smooth(xf, qf, xb, qb []float64, n int, xs, qs []float64) error {
	f := append([]float64(nil), qf[:n*n]...)
	b := append([]float64(nil), qb[:n*n]...)
	var w Work
	if err := Inverse(f, n, &w); err != nil {
		return err
	}
	if err := Inverse(b, n, &w); err != nil {
		return err
	}
	for i := range f {
		qs[i] = f[i] + b[i]
	}
	if err := Inverse(qs, n, &w); err != nil {
		return err
	}
	xx := make([]float64, n)
	Mul(N, N, n, 1, n, 1, f, xf, 0, xx)
	Mul(N, N, n, 1, n, 1, b, xb, 1, xx)
	Mul(N, N, n, 1, n, 1, qs, xx, 0, xs)
	return nil
}
