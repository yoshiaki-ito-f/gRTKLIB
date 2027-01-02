package rtcm3

import (
	"math"
	"math/bits"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	bitio "github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

const (
	maxCells = 64
	rangeMS  = coord.C * 0.001 // 光が1 ms に進む距離(m)
	p2m10    = 0.0009765625
	p2m24    = 5.960464477539063e-08

	maxFineRange = 292.7  // 書ける擬似距離の端数(m)
	maxFinePhase = 1171.0 // 書ける位相の端数(m)
	maxFineRate  = 1.6384 // 書ける変化率の端数(m/s)
)

// msmSystems は、番号 1071〜1137 の10ごとの系。
var msmSystems = [...]gnss.System{gnss.GPS, gnss.GLONASS, gnss.Galileo, gnss.SBAS, gnss.QZSS, gnss.BeiDou, gnss.NavIC}

// msmOf は、番号 msg の系と、MSM の種類(1〜7)を返す。MSM でなければ 0。
func msmOf(msg int) (sys gnss.System, form int) {
	i, form := (msg-1070)/10, msg%10
	if msg < 1071 || i >= len(msmSystems) || form < 1 || form > 7 {
		return 0, 0
	}
	return msmSystems[i], form
}

// msmSignals は、MSM の信号番号-1 と観測コードの対応。規格に無い次の信号は、RTKLIB が使う仮の番号で書く。
// GLONASS の 3I〜6X、Galileo の 6D〜8X のうち規格に無いもの、QZSS の 1E、1Z、1B、6E、6Z、5D、5P、5Z、BeiDou の
// 1S、1L、1Z、6D、6P、6Z、7P、7Z、8D、8P、8X、NavIC の 5A 以外。Galileo の 8I は、gnss.Code の名前では 8L である。
var msmSignals = map[gnss.System]map[string]int{
	gnss.GPS: {"1C": 1, "1P": 2, "1W": 3, "2C": 7, "2P": 8, "2W": 9, "2S": 14, "2L": 15, "2X": 16, "5I": 21, "5Q": 22, "5X": 23,
		"1S": 29, "1L": 30, "1X": 31, "1Y": 2, "1M": 2, "1N": 2, "2D": 8, "2Y": 8, "2M": 8, "2N": 8},
	gnss.GLONASS: {"1C": 1, "1P": 2, "2C": 7, "2P": 8, "3I": 13, "3Q": 14, "3X": 15, "4A": 17, "4B": 18, "4X": 19, "6A": 21, "6B": 22, "6X": 23},
	gnss.Galileo: {"1C": 1, "1A": 2, "1B": 3, "1X": 4, "1Z": 5, "6C": 7, "6A": 8, "6B": 9, "6X": 10, "6Z": 11, "7I": 13, "7Q": 14, "7X": 15,
		"8L": 17, "8Q": 18, "8X": 19, "5I": 21, "5Q": 22, "5X": 23},
	gnss.QZSS: {"1C": 1, "1E": 2, "1Z": 5, "1B": 6, "6S": 8, "6L": 9, "6X": 10, "6E": 11, "6Z": 12, "2S": 14, "2L": 15, "2X": 16,
		"5I": 21, "5Q": 22, "5X": 23, "5D": 24, "5P": 25, "5Z": 26, "1S": 29, "1L": 30, "1X": 31},
	gnss.SBAS: {"1C": 1, "5I": 21, "5Q": 22, "5X": 23},
	gnss.BeiDou: {"2I": 1, "2Q": 2, "2X": 3, "1S": 4, "1L": 5, "1Z": 6, "6I": 7, "6Q": 8, "6X": 9, "6D": 10, "6P": 11, "6Z": 12,
		"7I": 13, "7Q": 14, "7X": 15, "8D": 17, "8P": 18, "8X": 19, "5D": 21, "5P": 22, "5X": 23, "7D": 24, "7P": 25, "7Z": 26,
		"1D": 29, "1P": 30, "1X": 31},
	gnss.NavIC: {"1D": 1, "1P": 2, "1X": 3, "9A": 7, "9B": 8, "9C": 9, "9X": 10, "5A": 21, "5B": 22, "5C": 23, "5X": 24},
}

// msmSignal は、観測コードの信号番号-1 を返す。無ければ ok が false になる。
func msmSignal(sys gnss.System, c gnss.Code) (i int, ok bool) {
	if c == 0 {
		return 0, false
	}
	i, ok = msmSignals[sys][c.String()]
	return i, ok
}

// frequency は、搬送波の周波数を返す。測位で使わない信号の周波数も含む。分からなければ 0。
func frequency(sys gnss.System, c gnss.Code, fcn int) float64 {
	switch band := c.Band(); {
	case sys == gnss.GLONASS && band == 3:
		return 1.202025e9
	case sys == gnss.GLONASS && band == 4:
		return 1.600995e9
	case sys == gnss.GLONASS && band == 6:
		return 1.248060e9
	case sys == gnss.NavIC && band == 1:
		return gnss.FreqL1
	}
	return gnss.Frequency(sys, c, fcn)
}

// appendMSM は、系 sys の観測を、1つに64個までの信号が入るように分けて書く。
func (e *Encoder) appendMSM(b []byte, sys gnss.System, form, msg int, t gtime.Time, obs []gnss.Observation, more bool) []byte {
	var list []*gnss.Observation
	codes := map[gnss.Code]bool{}
	for i := range obs {
		if obs[i].Sat.System() != sys {
			continue
		}
		list = append(list, &obs[i])
		for j := range obs[i].Signal {
			if c := obs[i].Signal[j].Code; c != 0 {
				codes[c] = true
			}
		}
	}
	n := 0
	if len(codes) > 0 {
		n = maxCells / len(codes)
	}
	if n == 0 { // 衛星が無くても、時刻と区切りを知らせるために、空のメッセージを書く
		return e.appendMSMPart(b, sys, form, msg, t, nil, more)
	}
	for len(list) > 0 {
		k := min(n, len(list))
		b = e.appendMSMPart(b, sys, form, msg, t, list[:k], more || k < len(list))
		list = list[k:]
	}
	return b
}

// cell は、1衛星の1信号の、書く値。0 は値なし。
type cell struct {
	rng, phase, rate float64 // 衛星ごとの概略値との差(m、m/s)
	lock, snr        float64
	half             bool
}

func (e *Encoder) appendMSMPart(b []byte, sys gnss.System, form, msg int, t gtime.Time, obs []*gnss.Observation, more bool) []byte {
	// どの衛星の、どの信号があるか。番号の小さいものから並べる。
	var signals [maxCells]uint32 // 衛星ごと。添字は衛星の番号-1
	var at [maxCells]*gnss.Observation
	var satMask uint64
	var sigMask uint32
	for _, o := range obs {
		i := o.Sat.PRN() - 1
		switch sys {
		case gnss.QZSS:
			i -= 192
		case gnss.SBAS:
			i -= 119
		}
		for j := range o.Signal {
			if s, ok := msmSignal(sys, o.Signal[j].Code); ok && i >= 0 && i < len(at) {
				signals[i] |= 1 << (31 - s)
				at[i] = o
			}
		}
		if i >= 0 && i < len(at) && signals[i] != 0 {
			satMask |= 1 << (63 - i)
			sigMask |= signals[i]
		}
	}

	w := new(bitio.Writer)
	w.Put(12, msg, 12, e.StationID)
	switch sys {
	case gnss.GLONASS:
		_, tow := gtime.GPSToUTC(t).Add(moscow).GPS()
		w.Put(3, int(tow/86400), 27, round(math.Mod(tow, 86400)*1e3))
	case gnss.BeiDou:
		_, tow := gtime.GPSToBDT(t).GPS()
		w.Put(30, round(tow*1e3))
	default:
		_, tow := t.GPS()
		w.Put(30, round(tow*1e3))
	}
	w.Put(1, flag(more), 3, 0, 7, 0, 2, 0, 2, 0, 1, 0, 3, 0)
	w.Put(32, int(satMask>>32), 32, int(satMask&0xFFFFFFFF), 32, int(sigMask))
	for i := range at {
		if at[i] == nil {
			continue
		}
		for s := range 32 {
			if m := uint32(1) << (31 - s); sigMask&m != 0 {
				w.Put(1, flag(signals[i]&m != 0))
			}
		}
	}

	var rough []satellite
	var cells []cell
	for i, o := range at {
		if o == nil {
			continue
		}
		fcn, known := e.channel(o.Sat)
		r := roughOf(sys, o, fcn, known)
		rough = append(rough, r)
		part := make([]cell, bits.OnesCount32(signals[i]))
		for j := range o.Signal {
			if s, ok := msmSignal(sys, o.Signal[j].Code); ok {
				k := bits.OnesCount32(signals[i] >> (31 - s) >> 1)
				part[k] = e.fine(sys, o, &o.Signal[j], fcn, r)
			}
		}
		cells = append(cells, part...)
	}
	writeSatellites(w, form, rough)
	writeCells(w, form, cells)
	return appendMessage(b, w)
}

// satellite は、1衛星の概略値。
type satellite struct {
	rng  float64 // 擬似距離を、1/1024 ms の刻みで丸めたもの(m)
	rate float64 // 変化率(m/s)
	info int     // GLONASS の周波数チャンネル+7。分からなければ 15
}

// roughOf は、概略値を、値のある最初の信号から求める。
func roughOf(sys gnss.System, o *gnss.Observation, fcn int, known bool) (r satellite) {
	for j := range o.Signal {
		s := &o.Signal[j]
		if _, ok := msmSignal(sys, s.Code); !ok {
			continue
		}
		if r.rng == 0 && s.Range != 0 {
			r.rng = float64(float64(round(s.Range/rangeMS/p2m10))*rangeMS) * p2m10
		}
		if f := frequency(sys, s.Code, fcn); r.rate == 0 && s.Doppler != 0 && f > 0 {
			r.rate = float64(round(float64(-float64(s.Doppler)*coord.C) / f))
		}
	}
	if sys == gnss.GLONASS {
		if r.info = 15; known {
			r.info = fcn + 7
		}
	}
	return r
}

// fine は、信号 s の、概略値との差を求める。
func (e *Encoder) fine(sys gnss.System, o *gnss.Observation, s *gnss.Signal, fcn int, r satellite) (c cell) {
	lambda := 0.0
	if f := frequency(sys, s.Code, fcn); f != 0 {
		lambda = coord.C / f
	}
	slip := s.LLI&gnss.LLISlip != 0
	a := e.arc(o.Sat, s.Code)
	if s.Range != 0 {
		c.rng = s.Range - r.rng
	}
	if s.Phase != 0 && lambda > 0 {
		c.phase = float64(s.Phase*lambda) - r.rng
	}
	if s.Doppler != 0 && lambda > 0 {
		c.rate = float64(-float64(s.Doppler)*lambda) - r.rate
	}
	// 位相は擬似距離と整数波長だけずれるので、書ける範囲に収まるように引いておく。引く長さを変えるときは、
	// 追尾が途切れたと知らせる。
	if slip || math.Abs(c.phase-a.bias) > maxFinePhase {
		slip = true
		if a.bias = 0; lambda > 0 {
			a.bias = float64(round(c.phase/lambda)) * lambda
		}
	}
	// RTKLIB は、位相の無い信号でも引き、正しくない位相を書く。
	if c.phase != 0 {
		c.phase -= a.bias
	}
	c.lock = a.lock(o.Time, slip)
	c.half = s.LLI&gnss.LLIHalfCycle != 0
	c.snr = s.SNRdB()
	return c
}

func writeSatellites(w *bitio.Writer, form int, list []satellite) {
	rng := func(r satellite) int { // 1/1024 ms の単位。書けなければ負
		if r.rng <= 0 || r.rng > rangeMS*255 {
			return -1
		}
		return round(r.rng / rangeMS / p2m10)
	}
	if form >= 4 {
		for _, r := range list {
			if v := rng(r); v < 0 {
				w.Put(8, 255)
			} else {
				w.Put(8, v>>10)
			}
		}
	}
	rate := form == 5 || form == 7
	if rate {
		for _, r := range list {
			w.Put(4, r.info)
		}
	}
	for _, r := range list {
		w.Put(10, max(rng(r), 0))
	}
	if rate {
		for _, r := range list {
			if math.Abs(r.rate) > 8191 {
				w.Put(14, -8192)
			} else {
				w.Put(14, round(r.rate))
			}
		}
	}
}

func writeCells(w *bitio.Writer, form int, list []cell) {
	// put は、刻み unit の n ビットの値を書く。値が無いか、limit を超えるなら、値なしを表す最小の値にする。
	put := func(n int, v, limit float64, scale func(float64) float64) {
		if v == 0 || math.Abs(v) > limit {
			w.Put(n, -1<<(n-1))
		} else {
			w.Put(n, round(scale(v)))
		}
	}
	length := func(unit float64) func(float64) float64 {
		return func(v float64) float64 { return v / rangeMS / unit }
	}
	high := form >= 6
	if form != 2 {
		for _, c := range list {
			if high {
				put(20, c.rng, maxFineRange, length(p2m29))
			} else {
				put(15, c.rng, maxFineRange, length(p2m24))
			}
		}
	}
	if form == 1 {
		return
	}
	for _, c := range list {
		if high {
			put(24, c.phase, maxFinePhase, length(p2m31))
		} else {
			put(22, c.phase, maxFinePhase, length(p2m29))
		}
	}
	for _, c := range list {
		if high {
			w.Put(10, longLock(c.lock))
		} else {
			w.Put(4, shortLock(c.lock))
		}
	}
	for _, c := range list {
		w.Put(1, flag(c.half))
	}
	if form < 4 {
		return
	}
	for _, c := range list {
		if high {
			w.Put(10, round(c.snr/0.0625))
		} else {
			w.Put(6, round(c.snr))
		}
	}
	if form == 5 || form == 7 {
		for _, c := range list {
			put(15, c.rate, maxFineRate, func(v float64) float64 { return v / 0.0001 })
		}
	}
}

// shortLock は、追尾時間(s)を4ビットの番号に直す。
func shortLock(t float64) int {
	n := 0
	for limit := 0.032; n < 15 && t >= limit; limit *= 2 {
		n++
	}
	return n
}

// longLock は、追尾時間(s)を10ビットの番号に直す。64 ms までは 1 ms の刻みで、その後は2倍ごとに
// 32個ずつの番号を使う。
func longLock(t float64) int {
	if t < 0 {
		return 0
	}
	if t >= 67108.864 {
		return 704
	}
	ms := int(t * 1000)
	if t < 0.064 {
		return ms
	}
	k := 0
	for limit := 0.064; t >= limit; limit *= 2 {
		k++
	}
	return ms>>k + 32*k
}
