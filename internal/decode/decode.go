// Package decode は、バイト列で届く形式(RTCM3、BINEX、QZSS L6)の解読器に共通の型を定める。
package decode

import "github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"

// Event は、1バイトを渡したときに解読できたもの。値の多くは MALIB の戻り値と同じ。
type Event int

const (
	None        Event = 0
	Observation Event = 1  // 1エポックの観測がそろった
	Ephemeris   Event = 2  // 放送暦
	Station     Event = 5  // 観測点の情報
	Correction  Event = 10 // SSR か電離層の補正
	Invalid     Event = -1 // 壊れているか、使わないメッセージ
)

// Options は、解読器の作り方。
type Options struct {
	// Time は、週番号を決める基準にする時刻(GPS時刻)。ゼロ値なら、最初に必要に
	// なったときに Clock の時刻を使う。
	Time  gtime.Time
	Clock gtime.Clock // nil なら gtime.SystemClock
	// Codes は、MALIB の受信機オプション(inpstrN の rcvopt、misc-rtcmopt)。
	Codes string
}

// Now は現在の GPS 時刻を返す。
func (o *Options) Now() gtime.Time {
	if o.Clock == nil {
		return gtime.UTCToGPS(gtime.SystemClock{}.Now())
	}
	return gtime.UTCToGPS(o.Clock.Now())
}

// AdjustWeek は、週内の秒 tow を、t に最も近い週の時刻に直す。
func AdjustWeek(t gtime.Time, tow float64) gtime.Time {
	w, now := t.GPS()
	switch {
	case tow < now-302400:
		tow += 604800
	case tow > now+302400:
		tow -= 604800
	}
	return gtime.FromGPS(w, tow)
}

// UpdateIntervals は、SSR の更新間隔(s)。
var UpdateIntervals = [16]float64{1, 2, 5, 10, 15, 30, 60, 120, 240, 300, 600, 900, 1800, 3600, 7200, 10800}
