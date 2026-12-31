package lambda

import (
	"errors"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
)

func TestGolden(t *testing.T) {
	golden.Each(t, "lambda", func(t *testing.T, in struct {
		N, M int
		A, Q golden.Fs
	}, out struct {
		Info int
		F, S golden.Fs
	}) {
		f, s, err := Solve(in.N, in.M, in.A.Slice(), in.Q.Slice())
		if (err != nil) != (out.Info != 0) {
			t.Fatalf("err=%v、正解の info=%d", err, out.Info)
		}
		if err == nil {
			golden.Same(t, "F", f, out.F.Slice())
			golden.Same(t, "s", s, out.S.Slice())
		}
	})
}

// TestSolve は、教科書(de Jonge と Tiberius)の3変数の例を解く。
func TestSolve(t *testing.T) {
	a := []float64{5.450, 3.100, 2.970}
	q := []float64{6.290, 5.978, 0.544, 5.978, 6.292, 2.340, 0.544, 2.340, 6.288}
	f, s, err := Solve(3, 2, a, q)
	if err != nil {
		t.Fatal(err)
	}
	for i, w := range []float64{5, 3, 4, 6, 4, 4} {
		if d := f[i] - w; d > 1e-9 || d < -1e-9 {
			t.Fatalf("候補 %v", f)
		}
	}
	if s[0] < 0.2 || s[0] > 0.25 || s[1] < 0.3 || s[1] > 0.32 {
		t.Errorf("残差 %v", s)
	}
	z, err := Reduce(3, q)
	if err != nil || len(z) != 9 {
		t.Fatalf("%v %v", z, err)
	}
	if g, r, err := Search(3, 2, a, q); err != nil || r[0]-s[0] > 1e-9 || g[0] != 5 {
		t.Errorf("無相関化をしない探索 %v %v %v", g, r, err)
	}
	if _, _, err := Solve(1, 2, a, []float64{0}); !errors.Is(err, ErrNotPositive) {
		t.Error(err)
	}
}
