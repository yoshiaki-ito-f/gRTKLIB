// Package column は、桁の決まった文字の欄を読む。
package column

import (
	"bytes"
	"math"
	"strconv"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Bytes は、行 b の i 文字目から n 文字を返す。行が短ければ、ある分だけを返す。
func Bytes(b []byte, i, n int) []byte {
	if i >= len(b) {
		return nil
	}
	return b[i:min(i+n, len(b))]
}

// Text は、後ろの空白を除いた欄を返す。
func Text(b []byte, i, n int) string { return string(bytes.TrimRight(Bytes(b, i, n), " ")) }

// Float は欄を実数として読む。読めなければ 0。
func Float(b []byte, i, n int) float64 {
	v, _ := ParseFloat(Bytes(b, i, n))
	return v
}

// Int は欄を整数として読む。読めなければ 0。
func Int(b []byte, i, n int) int { return ToInt(Float(b, i, n)) }

// ToInt は 0 に近い側に丸める。int32 に収まらない値は 0 とする。
func ToInt(v float64) int {
	if !(math.Abs(v) < 1<<31) {
		return 0
	}
	return int(v)
}

// Epoch は「年 月 日 時 分 秒」の欄を読む。
func Epoch(b []byte, i, n int) (gtime.Time, bool) {
	t, err := gtime.ParseCalendar(string(Bytes(b, i, n)))
	return t, err == nil
}

// Floats は、空白で区切った実数を、dst がいっぱいになるか、読めない文字に当たるまで読み、
// 読んだ数を返す。
func Floats(b []byte, dst []float64) int {
	for i, f := range bytes.Fields(b) {
		if i >= len(dst) {
			break
		}
		v, ok := ParseFloat(f)
		if !ok {
			return i
		}
		dst[i] = v
	}
	return min(len(bytes.Fields(b)), len(dst))
}

var pow10 = [...]float64{1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11,
	1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22}

// ParseFloat は、先頭の空白を飛ばして、続く数値を読む。C の sscanf("%lf") と同じく、
// 数値の後ろに余分な文字があってもよい。指数の文字は E と D のどちらでもよい。
func ParseFloat(b []byte) (float64, bool) {
	i := 0
	for i < len(b) && (b[i] == ' ' || b[i] == '\t') {
		i++
	}
	start, neg := i, false
	if i < len(b) && (b[i] == '-' || b[i] == '+') {
		neg = b[i] == '-'
		i++
	}
	var mant uint64
	digits, frac, point := 0, 0, false
	for ; i < len(b); i++ {
		if b[i] == '.' && !point {
			point = true
			continue
		}
		if b[i] < '0' || b[i] > '9' {
			break
		}
		if digits < 19 {
			mant = mant*10 + uint64(b[i]-'0')
		}
		digits++
		if point {
			frac++
		}
	}
	if digits == 0 {
		return 0, false
	}
	exp, end := 0, i
	if i < len(b) && (b[i] == 'E' || b[i] == 'e' || b[i] == 'D' || b[i] == 'd') {
		j, eneg := i+1, false
		if j < len(b) && (b[j] == '-' || b[j] == '+') {
			eneg = b[j] == '-'
			j++
		}
		k := j
		for ; j < len(b) && b[j] >= '0' && b[j] <= '9'; j++ {
			exp = min(exp*10+int(b[j]-'0'), 9999)
		}
		if j > k {
			end = j
			if eneg {
				exp = -exp
			}
		}
	}
	// 仮数と10のべきがどちらも正確に表せるなら、1回の演算で正しく丸まる。
	if e := exp - frac; digits <= 19 && mant <= 1<<53 && -22 <= e && e <= 22 {
		v := float64(mant)
		if e < 0 {
			v /= pow10[-e]
		} else {
			v *= pow10[e]
		}
		if neg {
			v = -v
		}
		return v, true
	}
	s := []byte(string(b[start:end]))
	for i, c := range s {
		if c == 'D' || c == 'd' {
			s[i] = 'E'
		}
	}
	v, err := strconv.ParseFloat(string(s), 64)
	if err != nil && v == 0 {
		return 0, false
	}
	return v, true
}
