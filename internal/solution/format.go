package solution

import (
	"math"
	"strconv"
)

// line は1行を組み立てる。C の printf と同じ文字列を作る。
type line struct {
	b   []byte
	sep string
}

func (l *line) str(s string) *line { l.b = append(l.b, s...); return l }

// pad は、start 以降を幅 width まで左から c で埋める。
func (l *line) pad(start, width int, c byte) {
	n := width - (len(l.b) - start)
	if n <= 0 {
		return
	}
	if c == '0' && len(l.b) > start && l.b[start] == '-' {
		start++
	}
	for range n {
		l.b = append(l.b, 0)
	}
	copy(l.b[start+n:], l.b[start:len(l.b)-n])
	for i := range n {
		l.b[start+i] = c
	}
}

func (l *line) num(v float64, width, prec int, c byte) *line {
	start := len(l.b)
	switch {
	case v != v:
		l.str("nan")
		c = ' '
	case math.IsInf(v, 0):
		if v < 0 {
			l.str("-")
		}
		l.str("inf")
		c = ' '
	default:
		l.b = strconv.AppendFloat(l.b, v, 'f', prec, 64)
	}
	l.pad(start, width, c)
	return l
}

// f は "%<width>.<prec>f"、z は "%0<width>.<prec>f"、d は "%<width>d"、zd は "%0<width>d"。
func (l *line) f(v float64, width, prec int) *line { return l.num(v, width, prec, ' ') }
func (l *line) z(v float64, width, prec int) *line { return l.num(v, width, prec, '0') }

func (l *line) d(v, width int) *line {
	start := len(l.b)
	l.b = strconv.AppendInt(l.b, int64(v), 10)
	l.pad(start, width, ' ')
	return l
}

func (l *line) zd(v, width int) *line {
	start := len(l.b)
	l.b = strconv.AppendInt(l.b, int64(v), 10)
	l.pad(start, width, '0')
	return l
}

// 以下は、区切り文字に続けて値を書く。
func (l *line) sf(v float64, width, prec int) *line { return l.str(l.sep).f(v, width, prec) }
func (l *line) sd(v, width int) *line               { return l.str(l.sep).d(v, width) }

// ss は、幅 width に右寄せした文字列を書く。
func (l *line) ss(s string, width int) *line {
	l.str(l.sep)
	start := len(l.b)
	l.str(s).pad(start, width, ' ')
	return l
}
