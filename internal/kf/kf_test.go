package kf

import (
	"math"
	"math/rand/v2"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

func TestFilterGolden(t *testing.T) {
	golden.Each(t, "filter", func(t *testing.T, in struct {
		N, M          int
		X, P, H, V, R golden.Fs
	}, out struct {
		Info int
		X, P golden.Fs
	}) {
		n := in.N
		s := NewState(n)
		full := in.P.Slice()
		for i := range n {
			s.Init(Key(i), 1, 1)
		}
		if s.Len() != n {
			t.Fatal(s.Len())
		}
		copy(s.x, in.X.Slice())
		for j := range n {
			copy(s.p[j*s.ld:][:n], full[j*n:][:n])
		}
		var o Obs
		diag := true
		for i := range in.M {
			var h []Coef
			for j := range n {
				if v := float64(in.H[j+i*n]); v != 0 {
					h = append(h, Coef{Key(j), v})
				}
			}
			o.Add(float64(in.V[i]), float64(in.R[i+i*in.M]), h...)
			for j := range in.M {
				diag = diag && (i == j || in.R[i+j*in.M] == 0)
			}
		}
		var cov []float64
		if !diag {
			cov = in.R.Slice()
		}
		var f Filter
		err := f.UpdateCov(s, &o, cov)
		if (err != nil) != (out.Info != 0) {
			t.Fatalf("err=%v、正解の info=%d", err, out.Info)
		}
		x, p := make([]float64, n), make([]float64, n*n)
		for i := range n {
			x[i] = s.X(Key(i))
			for j := range n {
				p[i+j*n] = s.Cov(Key(i), Key(j))
			}
		}
		golden.Same(t, "x", x, out.X.Slice())
		golden.Same(t, "P", p, out.P.Slice())
	})
}

// dense は、MALIB と同じく全状態を固定の位置に持つ素朴な実装。試験の比較相手。
type dense struct {
	n    int
	x, p []float64
}

func newDense(n int) *dense { return &dense{n, make([]float64, n), make([]float64, n*n)} }

func (d *dense) init(i int, x, v float64) {
	d.x[i] = x
	for j := range d.n {
		d.p[i+j*d.n], d.p[j+i*d.n] = 0, 0
	}
	d.p[i+i*d.n] = v
}

// update は rtkcmn.c の filter() と filter_() を文字どおり書いたもの。
func (d *dense) update(h, v, r []float64, m int) error {
	var ix []int
	for i := range d.n {
		if d.x[i] != 0 && d.p[i+i*d.n] > 0 {
			ix = append(ix, i)
		}
	}
	k := len(ix)
	x, p, hh := make([]float64, k), make([]float64, k*k), make([]float64, k*m)
	for i, a := range ix {
		x[i] = d.x[a]
		for j, b := range ix {
			p[i+j*k] = d.p[a+b*d.n]
		}
		for j := range m {
			hh[i+j*k] = h[a+j*d.n]
		}
	}
	f, q, kk := make([]float64, k*m), append([]float64(nil), r...), make([]float64, k*m)
	ik, pp := mat.Eye(k), make([]float64, k*k)
	mat.Mul(false, false, k, m, k, 1, p, hh, 0, f)
	mat.Mul(true, false, m, m, k, 1, hh, f, 1, q)
	if err := mat.Inverse(q, m, nil); err != nil {
		return err
	}
	mat.Mul(false, false, k, m, m, 1, f, q, 0, kk)
	mat.Mul(false, false, k, 1, m, 1, kk, v, 1, x)
	mat.Mul(false, true, k, k, m, -1, kk, hh, 1, ik)
	mat.Mul(false, false, k, k, k, 1, ik, p, 0, pp)
	for i, a := range ix {
		d.x[a] = x[i]
		for j, b := range ix {
			d.p[a+b*d.n] = pp[i+j*k]
		}
	}
	return nil
}

// TestAgainstDense は、状態の増減、分散の追加、フィルタ更新を乱数で繰り返し、
// 詰めた持ち方が固定の持ち方とビット単位で一致することを確かめる。
func TestAgainstDense(t *testing.T) {
	const n = 40
	rng := rand.New(rand.NewPCG(1, 2))
	s, d := NewState(n), newDense(n)
	var o Obs
	var f Filter
	same := func(step int) {
		t.Helper()
		for i := range n {
			if s.X(Key(i)) != d.x[i] {
				t.Fatalf("%d 回目: x[%d] = %v、正解は %v", step, i, s.X(Key(i)), d.x[i])
			}
			for j := range n {
				if a, b := s.Cov(Key(i), Key(j)), d.p[i+j*n]; a != b {
					t.Fatalf("%d 回目: P[%d,%d] = %v、正解は %v", step, i, j, a, b)
				}
			}
		}
	}
	for step := range 3000 {
		i := rng.IntN(n)
		switch op := rng.IntN(12); {
		case op < 4:
			x, v := rng.NormFloat64()*10, rng.Float64()*100+0.1
			s.Init(Key(i), x, v)
			d.init(i, x, v)
		case op < 5: // MALIB は initx(0,0) で状態を消す
			s.Drop(Key(i))
			d.init(i, 0, 0)
		case op < 6:
			s.Init(Key(i), 0, 0)
			d.init(i, 0, 0)
		case op < 7: // 値だけ 0 にした状態は、分散を保ったまま更新から外れる
			if s.Has(Key(i)) {
				x := float64(rng.IntN(2)) * rng.NormFloat64()
				s.Set(Key(i), x)
				d.x[i] = x
			}
		case op < 9:
			if s.Has(Key(i)) {
				q := rng.Float64()
				s.AddVar(Key(i), q)
				d.p[i+i*n] += q
			}
		default:
			m := 1 + rng.IntN(12)
			h, v, r := make([]float64, n*m), make([]float64, m), make([]float64, m*m)
			o.Reset()
			full := rng.IntN(2) == 0
			for a := range m {
				var row []Coef
				for range 1 + rng.IntN(5) {
					j := rng.IntN(n)
					if h[j+a*n] == 0 {
						h[j+a*n] = rng.NormFloat64()
						row = append(row, Coef{Key(j), h[j+a*n]})
					}
				}
				v[a] = rng.NormFloat64()
				r[a+a*m] = 1 + rng.Float64()
				o.Add(v[a], r[a+a*m], row...)
				for b := range a {
					if full {
						r[a+b*m] = 0.05 * rng.Float64()
						r[b+a*m] = r[a+b*m]
					}
				}
			}
			var cov []float64
			if full {
				cov = r
			}
			e1, e2 := f.UpdateCov(s, &o, cov), d.update(h, v, r, m)
			if (e1 != nil) != (e2 != nil) {
				t.Fatalf("%d 回目: %v / %v", step, e1, e2)
			}
		}
		if step%10 == 0 {
			same(step)
		}
	}
	same(3000)
	c := NewState(n)
	c.CopyFrom(s)
	if c.Hash() != s.Hash() || c.Len() != s.Len() {
		t.Error("複製が元と違います")
	}
	c.Init(3, 5, 5)
	c.AddVar(3, 1)
	if s.Cov(3, 3) == 6 {
		t.Error("複製の変更が元に及んでいます")
	}
}

func TestKeysSorted(t *testing.T) {
	s := NewState(10)
	for _, k := range []Key{7, 2, 9, 0, 5} {
		s.Init(k, float64(k)+1, 1)
	}
	s.Drop(2)
	s.Drop(2)
	want := []Key{0, 5, 7, 9}
	for i, k := range s.Keys() {
		if len(s.Keys()) != 4 || k != want[i] || s.X(k) != float64(k)+1 {
			t.Fatalf("%v", s.Keys())
		}
	}
	if s.Has(2) || s.X(2) != 0 || s.Var(2) != 0 {
		t.Error("消した状態が残っています")
	}
}

func TestUpdateSingular(t *testing.T) {
	s := NewState(2)
	s.Init(0, 1, 1)
	h := s.Hash()
	var o Obs
	o.Add(1, 0) // 計画行列が 0 で分散も 0
	var f Filter
	if err := f.Update(s, &o); err == nil {
		t.Error("特異な更新が成功しています")
	}
	if s.Hash() != h {
		t.Error("失敗した更新で状態が変わっています")
	}
}

func TestUpdateNaN(t *testing.T) {
	s := NewState(1)
	s.Init(0, math.NaN(), 1)
	if s.X(0) == s.X(0) {
		t.Error("NaN は NaN のまま持つ")
	}
}

// TestMove は、位置、速度、加速度の遷移が F*x、F*P*F' と一致することを確かめる。
func TestMove(t *testing.T) {
	const n, dt = 11, 0.7
	rng := rand.New(rand.NewPCG(3, 4))
	s := NewState(n)
	x, a := make([]float64, n), make([]float64, n*n)
	for i := range n {
		x[i] = rng.NormFloat64()
		s.Init(Key(i), x[i], 1)
		for j := range n {
			a[i+j*n] = rng.NormFloat64()
		}
	}
	p := make([]float64, n*n)
	mat.Mul(false, true, n, n, n, 1, a, a, 0, p)
	for i := range n {
		for j := range n {
			s.AddCov(Key(i), Key(j), p[i+j*n]-s.Cov(Key(i), Key(j)))
			p[i+j*n] = s.Cov(Key(i), Key(j))
		}
	}
	f := mat.Eye(n)
	for i := range 6 {
		f[i+1+(i+4)*n] = dt
	}
	for i := range 3 {
		f[i+1+(i+7)*n] = dt * dt / 2
	}
	if !s.Move(1, dt) {
		t.Fatal("動かせません")
	}
	fx, fp, want := make([]float64, n), make([]float64, n*n), make([]float64, n*n)
	mat.Mul(false, false, n, 1, n, 1, f, x, 0, fx)
	mat.Mul(false, false, n, n, n, 1, f, p, 0, fp)
	mat.Mul(false, true, n, n, n, 1, fp, f, 0, want)
	for i := range n {
		if d := s.X(Key(i)) - fx[i]; d > 1e-14 || d < -1e-14 {
			t.Errorf("x[%d] の差 %g", i, d)
		}
		for j := range n {
			if d := s.Cov(Key(i), Key(j)) - want[i+j*n]; d > 1e-13 || d < -1e-13 {
				t.Errorf("P[%d,%d] の差 %g", i, j, d)
			}
		}
	}
	s.Drop(5)
	if s.Move(1, dt) {
		t.Error("状態が欠けていても動かしました")
	}
}

// TestStable は、桁落ちに強い共分散の更新が、桁落ちの無い問題では普通の更新と一致し、初期分散が
// 観測誤差よりずっと大きい問題でも正しい分散を保つことを確かめる。
func TestStable(t *testing.T) {
	r := rand.New(rand.NewPCG(1, 2))
	build := func(big float64) (*State, *Obs, []float64) {
		s, o := NewState(12), new(Obs)
		for i := range 12 {
			s.Init(Key(i), 1+r.Float64(), big)
		}
		s.Init(5, 0, 1) // 使わない状態
		const m = 8
		cov := make([]float64, m*m)
		for i := range m {
			o.Add(r.NormFloat64(), 2e-4, Coef{Key(i % 3), r.NormFloat64()}, Coef{4, 0.19}, Coef{Key(5 + i%7), -0.19})
			for j := range m {
				cov[i+j*m] = 1e-4
			}
			cov[i+i*m] = 2e-4
		}
		return s, o, cov
	}
	for range 20 {
		s, o, cov := build(0.01)
		for _, c := range [][]float64{cov, nil} {
			a, b := NewState(12), NewState(12)
			a.CopyFrom(s)
			b.CopyFrom(s)
			if (&Filter{}).UpdateCov(a, o, c) != nil || (&Filter{Stable: true}).UpdateCov(b, o, c) != nil {
				t.Fatal("更新できません")
			}
			for i := range Key(12) {
				if math.Abs(a.X(i)-b.X(i)) > 1e-9 {
					t.Fatalf("状態 %d: %g、%g", i, a.X(i), b.X(i))
				}
				for j := range Key(12) {
					if math.Abs(a.Cov(i, j)-b.Cov(i, j)) > 1e-11 || b.Cov(i, j) != b.Cov(j, i) {
						t.Fatalf("共分散 %d,%d: %g、%g", i, j, a.Cov(i, j), b.Cov(i, j))
					}
				}
			}
		}
	}

	// 同じ状態を、差のある2つの観測で決める。事後の分散は、ほぼ観測誤差で決まる。
	s, o := NewState(2), new(Obs)
	s.Init(0, 1, 1e8)
	s.Init(1, 1, 1e8)
	o.Add(0, 1e-5, Coef{0, 1}, Coef{1, 1})
	o.Add(0, 1e-5, Coef{0, 1}, Coef{1, -1})
	f := Filter{Stable: true}
	for range 3 {
		if err := f.Update(s, o); err != nil {
			t.Fatal(err)
		}
		s.AddVar(0, 1e8)
	}
	s.AddVar(0, -1e8)
	if v := s.Var(1); math.Abs(v/(0.5e-5/3)-1) > 0.5 {
		t.Errorf("分散 %g", v)
	}
}

// TestRename は、番号を変えても、値と共分散が変わらないことを確かめる。
func TestRename(t *testing.T) {
	for _, x := range [][2]Key{{2, 9}, {7, 0}, {4, 5}, {7, 8}} {
		s := NewState(10)
		keys := []Key{1, 2, 4, 7}
		for i, k := range keys {
			s.Init(k, float64(i+1), 1)
			for _, j := range keys[:i+1] {
				s.AddCov(k, j, float64(10*k+j))
				s.AddCov(j, k, float64(10*j+k))
			}
		}
		old := NewState(10)
		old.CopyFrom(s)
		s.Rename(x[0], x[1])
		name := func(k Key) Key {
			if k == x[0] {
				return x[1]
			}
			return k
		}
		if s.Has(x[0]) || s.Len() != len(keys) {
			t.Errorf("%v: 番号 %v", x, s.Keys())
		}
		for _, a := range keys {
			if s.X(name(a)) != old.X(a) {
				t.Errorf("%v: %d の値 %g", x, a, s.X(name(a)))
			}
			for _, b := range keys {
				if s.Cov(name(a), name(b)) != old.Cov(a, b) {
					t.Errorf("%v: %d と %d の共分散 %g、正解は %g", x, a, b, s.Cov(name(a), name(b)), old.Cov(a, b))
				}
			}
		}
		last := NewState(10)
		last.CopyFrom(s)
		s.Rename(3, 6) // 未登録
		a, b := s.Keys()[0], s.Keys()[3]
		s.Rename(a, b) // 使っている番号
		if s.X(a) != last.X(a) || s.X(b) != last.X(b) || s.Len() != last.Len() || s.Has(6) {
			t.Errorf("%v: 変えられない番号で、状態が変わりました", x)
		}
	}
}
