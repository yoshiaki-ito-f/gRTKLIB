// Package lambda は、LAMBDA 法で整数最小二乗の解を求める。
//
// 無相関化は Teunissen の LAMBDA、探索は Chang らの修正 LAMBDA(MLAMBDA)による。行列は
// 列優先で、計算の順序は MALIB の lambda.c と同じ。
package lambda

import (
	"errors"
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

// 計算できない理由。
var (
	ErrNotPositive = errors.New("lambda: covariance matrix is not positive definite")
	ErrTooLong     = errors.New("lambda: search did not finish")
)

// maxLoop は、探索の繰り返しの上限。
const maxLoop = 80000

func round(x float64) float64 { return math.Floor(x + 0.5) }

func sign(x float64) float64 {
	if x <= 0 {
		return -1
	}
	return 1
}

// factorize は、Q = L'*diag(D)*L に分解する。
func factorize(n int, q []float64) (l, d []float64, err error) {
	l, d = make([]float64, n*n), make([]float64, n)
	a := append([]float64(nil), q[:n*n]...)
	for i := n - 1; i >= 0; i-- {
		if d[i] = a[i+i*n]; !(d[i] > 0) {
			return nil, nil, ErrNotPositive
		}
		r := math.Sqrt(d[i])
		for j := 0; j <= i; j++ {
			l[i+j*n] = a[i+j*n] / r
		}
		for k := 0; k < i; k++ {
			for j := k; j < i; j++ {
				a[j+k*n] -= float64(l[i+k*n] * l[i+j*n])
			}
		}
		r = l[i+i*n]
		for j := 0; j <= i; j++ {
			l[i+j*n] /= r
		}
	}
	return l, d, nil
}

// reduce は、z = Z'*a で相関が小さくなる整数の変換 Z を求め、L と D を変換後のものにする。
func reduce(n int, l, d []float64) (z []float64) {
	z = mat.Eye(n)
	for j, k := n-2, n-2; j >= 0; {
		if j <= k {
			for i := j + 1; i < n; i++ {
				mu := round(l[i+j*n])
				if mu == 0 {
					continue
				}
				for r := i; r < n; r++ {
					l[r+n*j] -= float64(mu * l[r+i*n])
				}
				for r := range n {
					z[r+n*j] -= float64(mu * z[r+i*n])
				}
			}
		}
		c := l[j+1+j*n]
		del := d[j] + float64(float64(c*c)*d[j+1])
		if del+1e-6 >= d[j+1] { // 数値誤差を見込んで比べる
			j--
			continue
		}
		eta, lam := d[j]/del, float64(d[j+1]*c)/del
		d[j], d[j+1] = float64(eta*d[j+1]), del
		for r := range j {
			a0, a1 := l[j+r*n], l[j+1+r*n]
			l[j+r*n] = float64(-c*a0) + a1
			l[j+1+r*n] = float64(eta*a0) + float64(lam*a1)
		}
		l[j+1+j*n] = lam
		for r := j + 2; r < n; r++ {
			l[r+j*n], l[r+(j+1)*n] = l[r+(j+1)*n], l[r+j*n]
		}
		for r := range n {
			z[r+j*n], z[r+(j+1)*n] = z[r+(j+1)*n], z[r+j*n]
		}
		k, j = j, n-2
	}
	return z
}

// search は、zs に近い整数の組を、残差の小さい順に m 個求める。
func search(n, m int, l, d, zs []float64) (zn, s []float64, err error) {
	zn, s = make([]float64, n*m), make([]float64, m)
	sum := make([]float64, n*n)
	dist, zb, z, step := make([]float64, n), make([]float64, n), make([]float64, n), make([]float64, n)
	found, worst, limit := 0, 0, 1e99

	k := n - 1
	zb[k] = zs[k]
	z[k] = round(zb[k])
	y := zb[k] - z[k]
	step[k] = sign(y)
	for count := 0; ; count++ {
		if count >= maxLoop {
			return nil, nil, ErrTooLong
		}
		now := dist[k] + float64(y*y)/d[k]
		if now >= limit || now != now {
			if k == n-1 {
				break
			}
			k++
			z[k] += step[k]
			y = zb[k] - z[k]
			step[k] = -step[k] - sign(step[k])
			continue
		}
		if k > 0 {
			k--
			dist[k] = now
			e := z[k+1] - zb[k+1]
			for i := 0; i <= k; i++ {
				sum[k+i*n] = sum[k+1+i*n] + float64(e*l[k+1+i*n])
			}
			zb[k] = zs[k] + sum[k+k*n]
			z[k] = round(zb[k])
			y = zb[k] - z[k]
			step[k] = sign(y)
			continue
		}
		if found < m {
			if found == 0 || now > s[worst] {
				worst = found
			}
			copy(zn[found*n:], z)
			s[found] = now
			found++
		} else {
			if now < s[worst] {
				copy(zn[worst*n:], z)
				s[worst] = now
				worst = 0
				for i := range s {
					if s[worst] < s[i] {
						worst = i
					}
				}
			}
			limit = s[worst]
		}
		z[0] += step[0]
		y = zb[0] - z[0]
		step[0] = -step[0] - sign(step[0])
	}
	for i := 0; i < m-1; i++ {
		for j := i + 1; j < m; j++ {
			if s[i] < s[j] {
				continue
			}
			s[i], s[j] = s[j], s[i]
			for k := range n {
				zn[k+i*n], zn[k+j*n] = zn[k+j*n], zn[k+i*n]
			}
		}
	}
	return zn, s, nil
}

// Solve は、実数の解 a(n個)と共分散 q(n×n)から、整数の候補 m 組(n×m)と、それぞれの
// 残差の二乗和を求める。残差の小さい順に並ぶ。
func Solve(n, m int, a, q []float64) (f, s []float64, err error) {
	if n <= 0 || m <= 0 {
		return nil, nil, ErrNotPositive
	}
	l, d, err := factorize(n, q)
	if err != nil {
		return nil, nil, err
	}
	z := reduce(n, l, d)
	zs := make([]float64, n)
	mat.Mul(mat.T, mat.N, n, 1, n, 1, z, a, 0, zs)
	e, s, err := search(n, m, l, d, zs)
	if err != nil {
		return nil, nil, err
	}
	f = make([]float64, n*m)
	return f, s, mat.Solve(mat.T, z, e, n, m, f)
}

// Reduce は、z = Z'*a で相関を小さくする整数の変換 Z(n×n)を求める。
func Reduce(n int, q []float64) ([]float64, error) {
	if n <= 0 {
		return nil, ErrNotPositive
	}
	l, d, err := factorize(n, q)
	if err != nil {
		return nil, err
	}
	return reduce(n, l, d), nil
}

// Search は、無相関化をせずに Solve と同じ候補を求める。
func Search(n, m int, a, q []float64) (f, s []float64, err error) {
	if n <= 0 || m <= 0 {
		return nil, nil, ErrNotPositive
	}
	l, d, err := factorize(n, q)
	if err != nil {
		return nil, nil, err
	}
	return search(n, m, l, d, a)
}
