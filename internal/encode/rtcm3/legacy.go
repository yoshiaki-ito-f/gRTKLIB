package rtcm3

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

const (
	legacySats = 31 // 1つのメッセージに入る衛星の数
	moscow     = 10800
)

// AppendObservations は、時刻 t の観測 obs から、番号 msg のメッセージを作って b に加える。MSM で1つに
// 入りきらなければ、いくつかに分ける。more は、同じ時刻の観測のメッセージが、まだ続くこと。
func (e *Encoder) AppendObservations(b []byte, msg int, t gtime.Time, obs []gnss.Observation, more bool) []byte {
	if sys, form := msmOf(msg); sys != 0 {
		return e.appendMSM(b, sys, form, msg, t, obs, more)
	}
	if KindOf(msg) != Observation {
		return b
	}
	glo := msg >= 1009
	form := msg - 1000
	if glo {
		form -= 8
	}
	return e.appendLegacy(b, msg, form, glo, t, obs, more)
}

// appendLegacy は、1001〜1004(GPS と SBAS)と 1009〜1012(GLONASS)を作る。form は、1:L1だけ、2:L1だけの
// 拡張、3:L1とL2、4:L1とL2の拡張。
func (e *Encoder) appendLegacy(b []byte, msg, form int, glo bool, t gtime.Time, obs []gnss.Observation, more bool) []byte {
	var list []*gnss.Observation
	for i := range obs {
		o := &obs[i]
		switch sys := o.Sat.System(); {
		case len(list) == legacySats:
		case glo:
			if _, ok := e.channel(o.Sat); ok && sys == gnss.GLONASS {
				list = append(list, o)
			}
		case sys == gnss.GPS, sys == gnss.SBAS:
			list = append(list, o)
		}
	}
	w := new(bits.Writer)
	w.Put(12, msg, 12, e.StationID)
	unit, ambBits := 299792.458, 8 // 擬似距離の整数部の単位(m)
	if glo {
		unit, ambBits = 599584.916, 7
		_, tow := gtime.GPSToUTC(t).Add(moscow).GPS()
		w.Put(27, round(math.Mod(tow, 86400)/0.001))
	} else {
		_, tow := t.GPS()
		w.Put(30, round(tow/0.001))
	}
	w.Put(1, flag(more), 5, len(list), 1, 0, 3, 0) // 平滑化なし
	for _, o := range list {
		prn := o.Sat.PRN()
		if o.Sat.System() == gnss.SBAS {
			prn -= 80
		}
		f1, f2 := gnss.FreqL1, gnss.FreqL2
		fcn, _ := e.channel(o.Sat)
		if glo {
			f1, f2 = gnss.FreqG1+float64(gnss.StepG1*float64(fcn)), gnss.FreqG2+float64(gnss.StepG2*float64(fcn))
		}
		v := e.legacySignals(o, glo, f1, f2, unit)
		w.Put(6, prn, 1, v.code1)
		if glo {
			w.Put(5, fcn+7, 25, v.range1)
		} else {
			w.Put(24, v.range1)
		}
		w.Put(20, v.phase1, 7, v.lock1)
		if form == 2 || form == 4 {
			w.Put(ambBits, v.amb, 8, v.snr1)
		}
		if form >= 3 {
			w.Put(2, v.code2, 14, v.range2, 20, v.phase2, 7, v.lock2)
		}
		if form == 4 {
			w.Put(8, v.snr2)
		}
	}
	return appendMessage(b, w)
}

func flag(v bool) int {
	if v {
		return 1
	}
	return 0
}

// legacy は、1衛星の、書く値。
type legacy struct {
	code1, range1, phase1, lock1, amb, snr1 int
	code2, range2, phase2, lock2, snr2      int
}

func (e *Encoder) legacySignals(o *gnss.Observation, glo bool, f1, f2, unit float64) legacy {
	v := legacy{phase1: -1 << 19, range2: -1 << 13, phase2: -1 << 19} // 値なし
	s1, s2 := &o.Signal[0], &o.Signal[1]
	if s2.Code.Band() != 2 { // SBAS の L5。RTKLIB は L2 として書くが、受け取る側で誤りになる
		s2 = new(gnss.Signal)
	}
	lam1, lam2 := coord.C/f1, coord.C/f2
	pr := 0.0 // 書いた擬似距離
	if s1.Range != 0 && s1.Code != 0 {
		v.amb = int(math.Floor(s1.Range / unit))
		v.range1 = round((s1.Range - float64(float64(v.amb)*unit)) / 0.02)
		pr = float64(float64(v.range1)*0.02) + float64(float64(v.amb)*unit)
		if s1.Phase != 0 {
			v.phase1 = legacyPhase(s1.Phase, pr, lam1)
		}
		if s2.Range != 0 && s2.Code != 0 && math.Abs(s2.Range-pr) <= 163.82 {
			v.range2 = round((s2.Range - pr) / 0.02)
		}
		if s2.Phase != 0 && s2.Code != 0 {
			v.phase2 = legacyPhase(s2.Phase, pr, lam2)
		}
	}
	lock := func(s *gnss.Signal) int {
		if s.Code == 0 {
			return 0
		}
		return legacyLock(int(e.arc(o.Sat, s.Code).lock(o.Time, s.LLI&gnss.LLISlip != 0)))
	}
	v.lock1, v.lock2 = lock(s1), lock(s2)
	v.snr1, v.snr2 = round(s1.SNRdB()/0.25), round(s2.SNRdB()/0.25)
	switch s1.Code.String() {
	case "1P":
		v.code1 = 1
	case "1W", "1Y", "1N":
		v.code1 = flag(!glo)
	}
	switch s2.Code.String() {
	case "2P":
		v.code2 = 1
	case "2Y":
		v.code2 = flag(!glo)
	case "2D":
		v.code2 = 2
	case "2W", "2N":
		v.code2 = 3
	}
	return v
}

// legacyPhase は、位相 phase(cycle)と擬似距離 rng(m)の差を、1500波長ごとに折り返して 0.5 mm の単位で返す。
// 差が20ビットに入らないときは、もう1回折り返す。RTKLIB は、入らない値をそのまま書く。
func legacyPhase(phase, rng, lambda float64) int {
	d := math.Mod(phase-rng/lambda+750, 1500) - 750
	v := round(d * lambda / 0.0005)
	if v <= -1<<19 {
		v = round((d + 1500) * lambda / 0.0005)
	}
	return v
}

// legacyLock は、追尾時間(s)を7ビットの番号に直す。
func legacyLock(t int) int {
	switch {
	case t < 0:
		return 0
	case t < 24:
		return t
	case t < 72:
		return (t + 24) / 2
	case t < 168:
		return (t + 120) / 4
	case t < 360:
		return (t + 408) / 8
	case t < 744:
		return (t + 1176) / 16
	case t < 937:
		return (t + 3096) / 32
	}
	return 127
}
