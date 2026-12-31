// Package golden は、MALIB の関数を直接呼んで作った正解データを単体試験で読む。
//
// 正解データはリポジトリに含めない。置き場所は環境変数 MALIB_GOLDEN_FUNC か、
// 既定の testdata/golden-func。見つからなければ、その試験は飛ばす。
package golden

import (
	"bufio"
	"encoding/json"
	"math"
	"os"
	"path/filepath"
	"runtime"
	"strconv"
	"testing"
)

// F は16進表記の文字列で書かれた実数。
type F float64

func (f *F) UnmarshalJSON(b []byte) error {
	var s string
	if err := json.Unmarshal(b, &s); err != nil {
		return err
	}
	v, err := strconv.ParseFloat(s, 64)
	*f = F(v)
	return err
}

// Fs は実数の並び。
type Fs []F

// Slice は []float64 に写したものを返す。
func (a Fs) Slice() []float64 {
	b := make([]float64, len(a))
	for i, v := range a {
		b[i] = float64(v)
	}
	return b
}

// V3 は先頭の3要素を返す。
func (a Fs) V3() [3]float64 { return [3]float64(a.Slice()[:3]) }

// Time は gtime_t の値。
type Time struct {
	Time int64
	Sec  F
}

// Dir は正解データの置き場所を返す。
func Dir() string {
	if d := os.Getenv("MALIB_GOLDEN_FUNC"); d != "" {
		return d
	}
	_, file, _, _ := runtime.Caller(0)
	return filepath.Join(filepath.Dir(file), "..", "..", "testdata", "golden-func")
}

// Each は、関数 name の正解データを1件ずつ f に渡す。
func Each[In, Out any](t *testing.T, name string, f func(t *testing.T, in In, out Out)) {
	t.Helper()
	fp, err := os.Open(filepath.Join(Dir(), name+".jsonl"))
	if os.IsNotExist(err) {
		t.Skipf("正解データがありません(MALIB_GOLDEN_FUNC で場所を指定できます): %v", err)
	}
	if err != nil {
		t.Fatal(err)
	}
	defer fp.Close()
	sc := bufio.NewScanner(fp)
	sc.Buffer(nil, 64<<20)
	n := 0
	for sc.Scan() {
		n++
		var rec struct {
			In  In
			Out Out
		}
		if err := json.Unmarshal(sc.Bytes(), &rec); err != nil {
			t.Fatalf("%s:%d: %v", name, n, err)
		}
		f(t, rec.In, rec.Out)
		if t.Failed() {
			t.Fatalf("%s の %d 件目で不一致", name, n)
		}
	}
	if err := sc.Err(); err != nil || n == 0 {
		t.Fatalf("%s: %d 件で読み終わりました: %v", name, n, err)
	}
}

// Same は、値がすべて一致する(0 の符号は区別しない)かどうかを調べる。
func Same(t *testing.T, what string, got, want []float64) {
	t.Helper()
	Near(t, what, got, want, 0, 0)
}

// Near は、差が |正解|×rel+abs 以内かどうかを調べる。
func Near(t *testing.T, what string, got, want []float64, rel, abs float64) {
	t.Helper()
	if len(got) != len(want) {
		t.Errorf("%s: 要素数 %d、正解は %d", what, len(got), len(want))
		return
	}
	for i, w := range want {
		g := got[i]
		if g == w || (math.IsNaN(g) && math.IsNaN(w)) {
			continue
		}
		if d := math.Abs(g - w); !(d <= math.Abs(w)*rel+abs) {
			t.Errorf("%s[%d] = %.17g、正解は %.17g(差 %.3g)", what, i, g, w, d)
			return
		}
	}
}
