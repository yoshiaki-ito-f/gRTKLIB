package mat

import (
	"errors"
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
)

type fs = golden.Fs

func TestMulGolden(t *testing.T) {
	type in struct {
		Tr          string
		N, K, M     int
		Alpha, Beta golden.F
		A, B, C     fs
	}
	golden.Each(t, "matmul", func(t *testing.T, in in, out struct{ C fs }) {
		c := make([]float64, in.N*in.K)
		if in.C != nil {
			c = in.C.Slice()
		} else {
			for i := range c {
				c[i] = math.NaN() // beta が 0 なら読まないこと
			}
		}
		Mul(in.Tr[0] == 'T', in.Tr[1] == 'T', in.N, in.K, in.M, float64(in.Alpha), in.A.Slice(), in.B.Slice(), float64(in.Beta), c)
		golden.Same(t, "C", c, out.C.Slice())
	})
}

func TestInverseGolden(t *testing.T) {
	var w Work
	golden.Each(t, "matinv", func(t *testing.T, in struct {
		N int
		A fs
	}, out struct {
		Info int
		A    fs
	}) {
		a := in.A.Slice()
		err := Inverse(a, in.N, &w)
		if (err != nil) != (out.Info != 0) {
			t.Fatalf("err=%v、正解の info=%d", err, out.Info)
		}
		if err == nil {
			golden.Same(t, "A", a, out.A.Slice())
		}
	})
}

func TestSolveGolden(t *testing.T) {
	golden.Each(t, "solve", func(t *testing.T, in struct {
		Tr   string
		N, M int
		A, Y fs
	}, out struct {
		Info int
		X    fs
	}) {
		x := make([]float64, in.N*in.M)
		err := Solve(in.Tr == "T", in.A.Slice(), in.Y.Slice(), in.N, in.M, x)
		if (err != nil) != (out.Info != 0) {
			t.Fatalf("err=%v、正解の info=%d", err, out.Info)
		}
		if err == nil {
			golden.Same(t, "X", x, out.X.Slice())
		}
	})
}

func TestLeastSquaresGolden(t *testing.T) {
	golden.Each(t, "lsq", func(t *testing.T, in struct {
		N, M int
		A, Y fs
	}, out struct {
		Info int
		X, Q fs
	}) {
		x, q := make([]float64, in.N), make([]float64, in.N*in.N)
		err := LeastSquares(in.A.Slice(), in.Y.Slice(), in.N, in.M, x, q)
		if (err != nil) != (out.Info != 0) {
			t.Fatalf("err=%v、正解の info=%d", err, out.Info)
		}
		if err == nil {
			golden.Same(t, "x", x, out.X.Slice())
			golden.Same(t, "Q", q, out.Q.Slice())
		}
	})
}

func TestSmoothGolden(t *testing.T) {
	golden.Each(t, "smoother", func(t *testing.T, in struct {
		N              int
		XF, QF, XB, QB fs
	}, out struct {
		Info   int
		XS, QS fs
	}) {
		x, q := make([]float64, in.N), make([]float64, in.N*in.N)
		err := Smooth(in.XF.Slice(), in.QF.Slice(), in.XB.Slice(), in.QB.Slice(), in.N, x, q)
		if (err != nil) != (out.Info != 0) {
			t.Fatalf("err=%v、正解の info=%d", err, out.Info)
		}
		golden.Same(t, "xs", x, out.XS.Slice())
		golden.Same(t, "Qs", q, out.QS.Slice())
	})
}

func TestInverseSingular(t *testing.T) {
	for _, a := range [][]float64{{0}, {1, 2, 2, 4}, {0, 0, 1, 1}} {
		n := int(math.Sqrt(float64(len(a))))
		b := append([]float64(nil), a...)
		if err := Inverse(b, n, nil); !errors.Is(err, ErrSingular) {
			t.Errorf("%v: err=%v", a, err)
		}
		golden.Same(t, "失敗時の入力", b, a)
	}
}

func TestInverseSmall(t *testing.T) {
	a := []float64{4, 2, 7, 6}
	if err := Inverse(a, 2, nil); err != nil {
		t.Fatal(err)
	}
	golden.Near(t, "A", a, []float64{0.6, -0.2, -0.7, 0.4}, 1e-14, 0)
}

func TestVectors(t *testing.T) {
	if c := Cross3([3]float64{1, 0, 0}, [3]float64{0, 1, 0}); c != [3]float64{0, 0, 1} {
		t.Error(c)
	}
	if u, ok := Normalize3([3]float64{0, 3, 4}); !ok || u != [3]float64{0, 0.6, 0.8} {
		t.Error(u, ok)
	}
	if _, ok := Normalize3([3]float64{}); ok {
		t.Error("長さ 0 のベクトルを正規化できてはならない")
	}
}
