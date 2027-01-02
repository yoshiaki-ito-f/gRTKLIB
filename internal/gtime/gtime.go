// Package gtime は GNSS で使う時刻とその変換を提供する。
//
// 時刻は、整数秒と1秒未満の端数に分けて持つ。1個の float64 で週内秒を
// 持つより細かく、ピコ秒の桁まで表せる。どの時刻系(GPST、UTC、BDT)の値かは
// 型では区別しないので、変数名か説明で示す。
package gtime

import (
	"fmt"
	"math"
	"strconv"
	"strings"
	"time"
)

// Time は時刻。ゼロ値は「時刻なし」を表す。
type Time struct {
	Sec  int64   // 1970-01-01 00:00:00 からの秒数(うるう秒を数えない)
	Frac float64 // 1秒未満の端数(0 以上 1 未満)
}

// Calendar は暦日と時分秒。
type Calendar struct {
	Year, Month, Day, Hour, Min int
	Sec                         float64
}

const (
	secPerDay  = 86400
	secPerWeek = 7 * secPerDay
)

// 各時刻系の週番号の起点。
var (
	gpsEpoch     = Date(1980, 1, 6, 0, 0, 0)
	galileoEpoch = Date(1999, 8, 22, 0, 0, 0)
	beidouEpoch  = Date(2006, 1, 1, 0, 0, 0)
	j2000        = Date(2000, 1, 1, 12, 0, 0)
)

// IsZero は時刻なしかどうかを返す。MALIB と同じく整数秒だけで判定する。
func (t Time) IsZero() bool { return t.Sec == 0 }

// Date は暦日と時分秒から時刻を作る。1970〜2099年の範囲外はゼロ値を返す。
// 時、分、秒は範囲を超えてもよく、繰り上げて計算する。
func Date(year, month, day, hour, min int, sec float64) Time {
	if year < 1970 || year > 2099 || month < 1 || month > 12 {
		return Time{}
	}
	doy := [...]int{1, 32, 60, 91, 121, 152, 182, 213, 244, 274, 305, 335}
	days := (year-1970)*365 + (year-1969)/4 + doy[month-1] + day - 2
	if year%4 == 0 && month >= 3 { // 1901〜2099年は4年ごとにうるう年
		days++
	}
	s := math.Floor(sec)
	return Time{
		Sec:  int64(days)*secPerDay + int64(hour)*3600 + int64(min)*60 + int64(s),
		Frac: sec - s,
	}
}

// Time は c を時刻に直す。
func (c Calendar) Time() Time { return Date(c.Year, c.Month, c.Day, c.Hour, c.Min, c.Sec) }

// Calendar は暦日と時分秒を返す。1970〜2099年で正しい。
func (t Time) Calendar() Calendar {
	// 1970年から始まる4年(うち3年目の1972年がうるう年)の月ごとの日数。
	mday := [...]int{31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31}
	days := int(t.Sec / secPerDay)
	sec := int(t.Sec - int64(days)*secPerDay)
	day, mon := days%1461, 0
	for ; mon < 48; mon++ {
		n := mday[mon%12]
		if mon == 25 {
			n = 29
		}
		if day < n {
			break
		}
		day -= n
	}
	return Calendar{
		Year: 1970 + days/1461*4 + mon/12, Month: mon%12 + 1, Day: day + 1,
		Hour: sec / 3600, Min: sec % 3600 / 60, Sec: float64(sec%60) + t.Frac,
	}
}

// Add は s 秒後の時刻を返す。
func (t Time) Add(s float64) Time {
	t.Frac += s
	f := math.Floor(t.Frac)
	t.Sec += int64(f)
	t.Frac -= f
	return t
}

// Sub は t-u を秒で返す。
func (t Time) Sub(u Time) float64 {
	return float64(t.Sec-u.Sec) + t.Frac - u.Frac
}

func fromWeek(epoch Time, week int, tow float64) Time {
	if tow < -1e9 || tow > 1e9 {
		tow = 0
	}
	s := math.Trunc(tow)
	return Time{Sec: epoch.Sec + secPerWeek*int64(week) + int64(s), Frac: tow - s}
}

func (t Time) week(epoch Time) (week int, tow float64) {
	sec := t.Sec - epoch.Sec
	w := sec / secPerWeek
	return int(w), float64(sec-w*secPerWeek) + t.Frac
}

// FromGPS は GPS 週番号と週内秒から時刻を作る。
func FromGPS(week int, tow float64) Time { return fromWeek(gpsEpoch, week, tow) }

// FromGalileo は Galileo(GST)の週番号と週内秒から時刻を作る。
func FromGalileo(week int, tow float64) Time { return fromWeek(galileoEpoch, week, tow) }

// FromBeiDou は BeiDou(BDT)の週番号と週内秒から時刻を作る。返す時刻も BDT。
func FromBeiDou(week int, tow float64) Time { return fromWeek(beidouEpoch, week, tow) }

// GPS は GPS 週番号と週内秒を返す。
func (t Time) GPS() (week int, tow float64) { return t.week(gpsEpoch) }

// Galileo は Galileo の週番号と週内秒を返す。
func (t Time) Galileo() (week int, tow float64) { return t.week(galileoEpoch) }

// BeiDou は BeiDou の週番号と週内秒を返す。t は BDT とする。
func (t Time) BeiDou() (week int, tow float64) { return t.week(beidouEpoch) }

// GPSToBDT は GPST を BDT に直す。
func GPSToBDT(t Time) Time { return t.Add(-14) }

// BDTToGPS は BDT を GPST に直す。
func BDTToGPS(t Time) Time { return t.Add(14) }

// DayOfYear は通日を返す。1月1日0時が 1.0。
func (t Time) DayOfYear() float64 {
	return t.Sub(Date(t.Calendar().Year, 1, 1, 0, 0, 0))/secPerDay + 1
}

// GMST は UTC と UT1-UTC(秒)からグリニッジ平均恒星時(rad)を求める。
func GMST(utc Time, ut1utc float64) float64 {
	ut1 := utc.Add(ut1utc)
	c := ut1.Calendar()
	ut := float64(float64(c.Hour)*3600) + float64(float64(c.Min)*60) + c.Sec
	t1 := Date(c.Year, c.Month, c.Day, 0, 0, 0).Sub(j2000) / 86400 / 36525
	t2 := float64(t1 * t1)
	t3 := float64(t2 * t1)
	gmst0 := 24110.54841 + float64(8640184.812866*t1) + float64(0.093104*t2) - float64(6.2e-6*t3)
	gmst := gmst0 + float64(1.002737909350795*ut)
	return math.Mod(gmst, 86400) * math.Pi / 43200
}

// JulianCenturyTT は UTC の時刻を、J2000.0 からのユリウス世紀(地球時)に直す。
func JulianCenturyTT(utc Time) float64 {
	return (UTCToGPS(utc).Sub(j2000) + 19 + 32.184) / 86400 / 36525
}

// Format は "2006/01/02 15:04:05.000" の形の文字列を返す。
// digits は秒の小数の桁数で、0〜12 に丸める。秒は四捨五入し、繰り上がりを処理する。
func (t Time) Format(digits int) string { return string(t.Append(nil, digits)) }

// Append は Format の結果を b に付け足す。
func (t Time) Append(b []byte, digits int) []byte {
	digits = min(max(digits, 0), 12)
	if 1-t.Frac < 0.5/pow10(digits) {
		t.Sec++
		t.Frac = 0
	}
	c := t.Calendar()
	width := 2
	if digits > 0 {
		width = digits + 3
	}
	return fmt.Appendf(b, "%04d/%02d/%02d %02d:%02d:%0*.*f",
		c.Year, c.Month, c.Day, c.Hour, c.Min, width, digits, c.Sec)
}

// String は小数3桁の文字列を返す。
func (t Time) String() string { return t.Format(3) }

func pow10(n int) float64 {
	p := 1.0
	for ; n > 0; n-- {
		p *= 10
	}
	return p
}

// ParseCalendar は "年 月 日 時 分 秒" を空白区切りで読む。
// 2桁の年は 80 未満を 2000 年代、80 以上を 1900 年代とする。
func ParseCalendar(s string) (Time, error) {
	f := strings.Fields(s)
	if len(f) < 6 {
		return Time{}, fmt.Errorf("gtime: %q: six values (year, month, day, hour, minute, second) are required", s)
	}
	var v [6]float64
	for i := range v {
		x, err := strconv.ParseFloat(f[i], 64)
		if err != nil || math.IsNaN(x) || math.Abs(x) > 1e6 {
			return Time{}, fmt.Errorf("gtime: %q: not a number: %q", s, f[i])
		}
		v[i] = x
	}
	if v[0] < 100 {
		if v[0] < 80 {
			v[0] += 2000
		} else {
			v[0] += 1900
		}
	}
	t := Date(int(v[0]), int(v[1]), int(v[2]), int(v[3]), int(v[4]), v[5])
	if t.IsZero() {
		return t, fmt.Errorf("gtime: %q: date out of range", s)
	}
	return t, nil
}

// AdjustGPSWeek は 10 ビットの週番号を、now(GPST)に最も近い周期の週番号に直す。
// now が古すぎるときは 2009-12-01 の週(1560)を基準にする。
func AdjustGPSWeek(week int, now Time) int {
	w, _ := now.GPS()
	w = max(w, 1560)
	return week + (w-week+1)/1024*1024
}

// Tolerance は同じエポックとみなす時刻差(秒)。
const Tolerance = 0.025

// InSpan は、t が ts 以上 te 以下で、間隔 interval 秒の格子に乗るかどうかを返す。
// ts、te はゼロ値なら制限なし、interval は 0 以下なら間引かない。
func InSpan(t, ts, te Time, interval float64) bool {
	if interval > 0 {
		_, tow := t.GPS()
		if math.Mod(tow+Tolerance, interval) > Tolerance*2 {
			return false
		}
	}
	return (ts.IsZero() || t.Sub(ts) >= -Tolerance) && (te.IsZero() || t.Sub(te) < Tolerance)
}

// Clock は現在時刻(UTC)を返す。実時間処理では SystemClock、再生試験では
// 記録に合わせて進む時計を渡す。
type Clock interface {
	Now() Time
}

// SystemClock は計算機の時計。
type SystemClock struct{}

// Now は現在の UTC を返す。
func (SystemClock) Now() Time { return FromStd(time.Now()) }

// FromStd は標準ライブラリの時刻を UTC の Time に直す。
func FromStd(t time.Time) Time {
	return Time{Sec: t.Unix(), Frac: float64(t.Nanosecond()) * 1e-9}
}
