package rtcm3

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// maxText は、アンテナの型などの長さの上限。
const maxText = 31

// Schedule は、送るメッセージと間隔。1013 に書く。
type Schedule struct {
	Message  int
	Interval float64 // s
}

// AppendStation は、観測点の情報 s から番号 msg(1013 以外)のメッセージを作って b に加える。
func (e *Encoder) AppendStation(b []byte, msg int, s *gnss.Station) []byte {
	w := new(bits.Writer)
	w.Put(12, msg, 12, e.StationID)
	text := func(t string) {
		t = t[:min(len(t), maxText)]
		w.Put(8, len(t))
		for i := range len(t) {
			w.Put(8, int(t[i]))
		}
	}
	switch msg {
	case 1005, 1006:
		// RTKLIB は切り捨てるので、受け取った位置をそのまま送り直しても、0.1 mm ずれることがある。
		pos := func(v float64) { w.Put(38, scaled(v, 0.0001)) }
		w.Put(6, 0, 1, 1, 1, 1, 1, 0, 1, 0) // ITRF の年、GPS、GLONASS、Galileo、仮想の基準局
		pos(s.Pos[0])
		w.Put(1, 1, 1, 0) // 観測の時計は1つ
		pos(s.Pos[1])
		w.Put(2, 0)
		pos(s.Pos[2])
		if msg == 1006 {
			h := 0
			if s.Height >= 0 && s.Height <= 6.5535 {
				h = scaled(s.Height, 0.0001)
			}
			w.Put(16, h)
		}
	case 1007, 1008, 1033:
		text(s.Antenna)
		w.Put(8, s.AntennaSetup)
		if msg != 1007 {
			text(s.AntennaSerial)
		}
		if msg == 1033 {
			text(s.Receiver)
			text(s.ReceiverVersion)
			text(s.ReceiverSerial)
		}
	case 1230:
		w.Put(1, flag(s.GLOAligned), 3, 0, 4, 15)
		for _, v := range s.GLOBias {
			n := scaled(v, 0.02)
			if n <= -32768 || n > 32767 {
				n = -32768 // 値なし
			}
			w.Put(16, n)
		}
	default:
		return b
	}
	return appendMessage(b, w)
}

// AppendSchedule は、時刻 t の 1013(送るメッセージの一覧)を作って b に加える。
func (e *Encoder) AppendSchedule(b []byte, t gtime.Time, list []Schedule) []byte {
	utc := gtime.GPSToUTC(t)
	mjd := 51544.5 + utc.Sub(gtime.Date(2000, 1, 1, 12, 0, 0))/86400
	day := math.Floor(mjd)
	w := new(bits.Writer)
	w.Put(12, 1013, 12, 0, 16, int(day), 17, int(math.Round((mjd-day)*86400)))
	w.Put(5, len(list), 8, int(math.Round(t.Sub(utc))))
	for _, s := range list {
		w.Put(12, s.Message, 1, 1, 16, int(math.Round(s.Interval*10)))
	}
	return appendMessage(b, w)
}
