package auxdata

import (
	"errors"
	"fmt"
	"io"
	"regexp"
	"strconv"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// ErrInput は、入力に問題があって処理を始めなかったことを示す。内容は表示してある。
var ErrInput = errors.New("not started because of input problems")

// Report は、入力の問題を表示する。
type Report struct {
	W      io.Writer
	Errors int
}

func (r *Report) Errorf(format string, a ...any) {
	r.Errors++
	fmt.Fprintf(r.W, "error: "+format+"\n", a...)
}

func (r *Report) Warnf(format string, a ...any) { fmt.Fprintf(r.W, "warning: "+format+"\n", a...) }

// Err は、ここまでに誤りがあれば ErrInput を返す。同じ段階の問題をまとめて表示するため、
// 段階の終わりで呼ぶ。
func (r *Report) Err() error {
	if r.Errors > 0 {
		return ErrInput
	}
	return nil
}

// Span は時刻の範囲。
type Span struct{ Start, End gtime.Time }

func (s Span) String() string { return s.Start.Format(0) + " - " + s.End.Format(0) }

// Extend は、両側に sec 秒広げる。
func (s Span) Extend(sec float64) Span { return Span{s.Start.Add(-sec), s.End.Add(sec)} }

// Overlap は、file が処理期間 period に重なるかどうかを調べる。まったく重ならなければ
// 誤り、一部が足りなければ警告とする。valid は、file に有効期間を加えた範囲。
func (r *Report) Overlap(what, path string, file, valid, period Span) {
	const tolerance = 1
	switch {
	case valid.End.Sub(period.Start) < 0 || valid.Start.Sub(period.End) > 0:
		r.Errorf("%s is outside the processing period: %s\n       file   %v\n       period %v", what, path, file, period)
	case valid.Start.Sub(period.Start) > tolerance:
		r.Warnf("%s does not cover %v: %s", what, Span{period.Start, valid.Start}, path)
		if valid.End.Sub(period.End) >= -tolerance {
			return
		}
		fallthrough
	case valid.End.Sub(period.End) < -tolerance:
		r.Warnf("%s does not cover %v: %s", what, Span{valid.End, period.End}, path)
	}
}

var (
	nameDate = regexp.MustCompile(`20\d{2}(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])`)
	nameDOY  = regexp.MustCompile(`(20\d{2})([0-3]\d{2})`)
)

// DateOfName は、ファイル名にある日付(年月日か、年と通日)を返す。
func DateOfName(name string) (gtime.Time, bool) {
	if s := nameDate.FindString(name); s != "" {
		v, _ := strconv.Atoi(s)
		return gtime.Date(v/10000, v/100%100, v%100, 0, 0, 0), true
	}
	if m := nameDOY.FindStringSubmatch(name); m != nil {
		y, _ := strconv.Atoi(m[1])
		if d, _ := strconv.Atoi(m[2]); d >= 1 && d <= 366 {
			return gtime.Date(y, 1, 1, 0, 0, 0).Add(float64(d-1) * 86400), true
		}
	}
	return gtime.Time{}, false
}

// CheckName は、ファイル名の日付が処理期間に合うかどうかを調べる。
func (r *Report) CheckName(what, path, base string, period Span) {
	d, ok := DateOfName(base)
	if ok && (d.Add(86400).Sub(period.Start) <= 0 || d.Sub(period.End) > 0) {
		r.Warnf("date in the name of the %s does not match the processing period %v: %s\n         the file has no week number, so its contents cannot be checked", what, period, path)
	}
}
