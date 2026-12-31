package postproc

import (
	"errors"
	"fmt"
	"io"
	"regexp"
	"strconv"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// ErrInput は、入力に問題があって処理を始めなかったことを示す。内容は表示してある。
var ErrInput = errors.New("入力に問題があるため、処理を始めませんでした")

// report は、入力の問題を表示する。
type report struct {
	w      io.Writer
	errors int
}

func (r *report) errorf(format string, a ...any) {
	r.errors++
	fmt.Fprintf(r.w, "error: "+format+"\n", a...)
}

func (r *report) warnf(format string, a ...any) { fmt.Fprintf(r.w, "warning: "+format+"\n", a...) }

// err は、ここまでに誤りがあれば ErrInput を返す。同じ段階の問題をまとめて表示するため、
// 段階の終わりで呼ぶ。
func (r *report) err() error {
	if r.errors > 0 {
		return ErrInput
	}
	return nil
}

// span は時刻の範囲。
type span struct{ start, end gtime.Time }

func (s span) String() string { return s.start.Format(0) + " - " + s.end.Format(0) }

// extend は、両側に sec 秒広げる。
func (s span) extend(sec float64) span { return span{s.start.Add(-sec), s.end.Add(sec)} }

// overlap は、file が処理期間 period に重なるかどうかを調べる。まったく重ならなければ
// 誤り、一部が足りなければ警告とする。valid は、file に有効期間を加えた範囲。
func (r *report) overlap(what, path string, file, valid, period span) {
	const tolerance = 1
	switch {
	case valid.end.Sub(period.start) < 0 || valid.start.Sub(period.end) > 0:
		r.errorf("%sが処理期間外です: %s\n       ファイル %v\n       処理期間 %v", what, path, file, period)
	case valid.start.Sub(period.start) > tolerance:
		r.warnf("%sが %v の分だけ足りません: %s", what, span{period.start, valid.start}, path)
		if valid.end.Sub(period.end) >= -tolerance {
			return
		}
		fallthrough
	case valid.end.Sub(period.end) < -tolerance:
		r.warnf("%sが %v の分だけ足りません: %s", what, span{valid.end, period.end}, path)
	}
}

var (
	nameDate = regexp.MustCompile(`20\d{2}(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])`)
	nameDOY  = regexp.MustCompile(`(20\d{2})([0-3]\d{2})`)
)

// dateOfName は、ファイル名にある日付(年月日か、年と通日)を返す。
func dateOfName(name string) (gtime.Time, bool) {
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

// checkName は、ファイル名の日付が処理期間に合うかどうかを調べる。
func (r *report) checkName(what, path, base string, period span) {
	d, ok := dateOfName(base)
	if ok && (d.Add(86400).Sub(period.start) <= 0 || d.Sub(period.end) > 0) {
		r.warnf("%sのファイル名の日付が、処理期間 %v と違います: %s\n         週番号を持たないファイルなので、中身では確かめられません", what, period, path)
	}
}
