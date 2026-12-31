package rtcm3

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

// add は、衛星 sat の観測の欄を返す。新しいエポックの最初なら、前の観測を捨てる。
func (d *Decoder) add(sat gnss.Sat) *gnss.Observation {
	if dt := d.obsTime.Sub(d.time); d.obsDone || dt > 1e-9 || dt < -1e-9 {
		d.obs, d.obsDone = d.obs[:0], false
	}
	for i := range d.obs {
		if d.obs[i].Sat == sat {
			return &d.obs[i]
		}
	}
	if len(d.obs) == 0 {
		d.obsTime = d.time
	}
	d.obs = append(d.obs, gnss.Observation{Time: d.time, Sat: sat})
	return &d.obs[len(d.obs)-1]
}

// slip は、追尾時間の番号 lock が前より小さいとき、追尾が途切れたとみなす。
func (d *Decoder) slip(sat gnss.Sat, i, lock int) gnss.LLI {
	a := &d.arc[sat][i]
	lost := (lock == 0 && a.lock == 0) || lock < a.lock
	a.lock = lock
	if lost {
		return gnss.LLISlip
	}
	return 0
}

func snr(v float64) uint16 {
	if v <= 0 || v >= 100 {
		return 0
	}
	return uint16(v/0.001 + 0.5)
}

func finished(sync bool) decode.Event {
	if sync { // 同じエポックの観測が続く
		return decode.None
	}
	return decode.Observation
}

// legacyObs は、1001〜1004(GPS と SBAS)と 1009〜1012(GLONASS)を読む。
// form は、1:L1だけ、2:L1だけの拡張、3:L1とL2、4:L1とL2の拡張。1 と 3 は、
// 擬似距離の整数部が無いため使わない。
func (d *Decoder) legacyObs(r *bits.Reader, form int, glo bool) decode.Event {
	head, record, todBits, rangeBits, ambBits, ambUnit := 52, 74, 30, 24, 8, 299792.458
	if glo {
		head, record, todBits, rangeBits, ambBits, ambUnit = 49, 79, 27, 25, 7, 599584.916
	}
	if form == 4 {
		record += 51
	}
	if r.Left() < head {
		return decode.Invalid
	}
	id := r.Int(12)
	t := r.Unsigned(todBits) * 0.001
	sync := r.Bool()
	n := r.Int(5)
	r.Skip(4) // 平滑化
	if !d.checkStation(id) {
		return decode.Invalid
	}
	if glo {
		d.setGLOTime(t)
	} else {
		d.setTOW(t)
	}
	if form == 1 || form == 3 {
		d.obsDone = !sync
		return finished(sync)
	}
	for ; n > 0 && r.Left() >= record; n-- {
		prn, code1, fcn := r.Int(6), r.Int(1), 0
		if glo {
			fcn = r.Int(5) - 7
		}
		pr := r.Unsigned(rangeBits)
		ppr1, lock1 := r.S(20), r.Int(7)
		pr = pr*0.02 + r.Unsigned(ambBits)*ambUnit
		cnr1 := r.Unsigned(8)
		sys, sat := gnss.GLONASS, gnss.NewSat(gnss.GLONASS, prn)
		if !glo {
			if sys = gnss.GPS; prn >= 40 {
				sys, prn = gnss.SBAS, prn+80
			}
			sat = gnss.NewSat(sys, prn)
		}
		var code2, lock2 int
		var pr21, ppr2 int64
		var cnr2 float64
		if form == 4 {
			code2, pr21, ppr2, lock2, cnr2 = r.Int(2), r.S(14), r.S(20), r.Int(7), r.Unsigned(8)
		}
		if sat == 0 {
			continue
		}
		if glo && d.channel[prn-1] == 0 {
			d.channel[prn-1] = fcn + 8
		}
		o := d.add(sat)
		set := func(i int, code gnss.Code, ppr int64, lock int, cnr float64) {
			s := &o.Signal[i]
			s.Code = code
			if ppr != -1<<19 {
				freq := gnss.Frequency(sys, code, fcn)
				s.Phase = pr*freq/coord.C + d.unroll(sat, i, float64(ppr)*0.0005*freq/coord.C)
			}
			s.LLI, s.SNR = d.slip(sat, i, lock), snr(cnr*0.25)
		}
		codes1, codes2 := [2]string{"1C", "1P"}, [4]string{"2X", "2P", "2D", "2W"}
		if glo {
			codes2 = [4]string{"2C", "2P", "2P", "2P"}
		}
		set(0, gnss.ParseCode(codes1[code1]), ppr1, lock1, cnr1)
		o.Signal[0].Range = pr
		if form == 4 {
			set(1, gnss.ParseCode(codes2[code2]), ppr2, lock2, cnr2)
			if pr21 != -1<<13 {
				o.Signal[1].Range = pr + float64(pr21)*0.02
			}
		}
	}
	if form == 4 {
		d.obsDone = !sync
	}
	return finished(sync)
}

// unroll は、位相と擬似距離の差の折り返し(±1500 cycle)を戻す。
func (d *Decoder) unroll(sat gnss.Sat, i int, cp float64) float64 {
	a := &d.arc[sat][i]
	switch {
	case a.phase == 0:
	case cp < a.phase-750:
		cp += 1500
	case cp > a.phase+750:
		cp -= 1500
	}
	a.phase = cp
	return cp
}

// msmSignals は、MSM の信号番号(1〜32)と観測コードの対応。空は未定義。
var msmSignals = map[gnss.System][32]string{
	gnss.GPS: {1: "1C", 2: "1P", 3: "1W", 7: "2C", 8: "2P", 9: "2W", 14: "2S", 15: "2L", 16: "2X",
		21: "5I", 22: "5Q", 23: "5X", 29: "1S", 30: "1L", 31: "1X"},
	gnss.GLONASS: {1: "1C", 2: "1P", 7: "2C", 8: "2P"},
	gnss.Galileo: {1: "1C", 2: "1A", 3: "1B", 4: "1X", 5: "1Z", 7: "6C", 8: "6A", 9: "6B", 10: "6X", 11: "6Z",
		13: "7I", 14: "7Q", 15: "7X", 17: "8I", 18: "8Q", 19: "8X", 21: "5I", 22: "5Q", 23: "5X"},
	gnss.QZSS: {1: "1C", 8: "6S", 9: "6L", 10: "6X", 14: "2S", 15: "2L", 16: "2X", 21: "5I", 22: "5Q", 23: "5X",
		29: "1S", 30: "1L", 31: "1X"},
	gnss.SBAS: {1: "1C", 21: "5I", 22: "5Q", 23: "5X"},
	gnss.BeiDou: {1: "2I", 2: "2Q", 3: "2X", 7: "6I", 8: "6Q", 9: "6X", 13: "7I", 14: "7Q", 15: "7X",
		21: "5D", 22: "5P", 23: "5X", 24: "7D", 29: "1D", 30: "1P", 31: "1X"},
	gnss.NavIC: {21: "5A"},
}

// msmForm は、MSM の種類ごとのビット数と刻み。
type msmForm struct {
	rate              bool // 位相の変化率がある
	code, phase       int  // ビット数
	codeUnit          float64
	phaseUnit         float64
	lock, cnr         int
	cnrUnit           float64
	satBits, cellBits int
}

var msmForms = map[int]msmForm{
	4: {false, 15, 22, p2m24, p2m29, 4, 6, 1, 18, 48},
	5: {true, 15, 22, p2m24, p2m29, 4, 6, 1, 36, 63},
	6: {false, 20, 24, p2m29, p2m31, 10, 10, 0.0625, 18, 65},
	7: {true, 20, 24, p2m29, p2m31, 10, 10, 0.0625, 36, 80},
}

const (
	p2m10   = 0.0009765625
	p2m24   = 5.960464477539063e-08
	rangeMS = coord.C * 0.001 // 光が1 ms に進む距離(m)
	unknown = -8              // GLONASS のチャンネルが不明
)

// msm は、MSM1〜7 を読む。1〜3 は、観測を取り出さず、時刻と区切りだけを使う。
func (d *Decoder) msm(r *bits.Reader, sys gnss.System, form int) decode.Event {
	if r.Left() < 157 {
		return decode.Invalid
	}
	id := r.Int(12)
	switch sys {
	case gnss.GLONASS:
		r.Skip(3) // 曜日
		d.setGLOTime(r.Unsigned(27) * 0.001)
	case gnss.BeiDou:
		d.setTOW(r.Unsigned(30)*0.001 + 14)
	default:
		d.setTOW(r.Unsigned(30) * 0.001)
	}
	sync := r.Bool()
	r.Skip(3 + 7 + 2 + 2 + 1 + 3)
	satMask, sigMask := r.U(64), r.U(32)
	if !d.checkStation(id) {
		return decode.Invalid
	}
	var sats, sigs []int
	for i := range 64 {
		if satMask>>(63-i)&1 != 0 {
			sats = append(sats, i+1)
		}
	}
	for i := range 32 {
		if sigMask>>(31-i)&1 != 0 {
			sigs = append(sigs, i)
		}
	}
	cells := len(sats) * len(sigs)
	if cells > 64 || r.Left() < cells {
		return decode.Invalid
	}
	cellMask := r.U(cells)
	has := func(sat, sig int) bool { return cellMask>>(cells-1-sat*len(sigs)-sig)&1 != 0 }
	f, ok := msmForms[form]
	if !ok {
		d.obsDone = !sync
		return finished(sync)
	}
	n := 0
	for m := cellMask; m != 0; m &= m - 1 {
		n++
	}
	if r.Left() < len(sats)*f.satBits+n*f.cellBits {
		return decode.Invalid
	}

	// 衛星ごとの値。
	rng, ext, rate := make([]float64, len(sats)), make([]int, len(sats)), make([]float64, len(sats))
	for i := range sats {
		if v := r.Int(8); v != 255 {
			rng[i] = float64(v) * rangeMS
		}
		ext[i] = 15
	}
	if f.rate {
		for i := range sats {
			ext[i] = r.Int(4)
		}
	}
	for i := range sats {
		if v := r.Unsigned(10); rng[i] != 0 {
			rng[i] += float64(float64(v*p2m10) * rangeMS)
		}
	}
	if f.rate {
		for i := range sats {
			if v := r.S(14); v != -1<<13 {
				rate[i] = float64(v)
			}
		}
	}
	// 信号ごとの値。
	type cell struct {
		code, phase, rate       float64
		hasCode, hasPhase, hasR bool
		lock                    int
		half                    bool
		cnr                     float64
	}
	c := make([]cell, n)
	fine := func(width int, unit float64) (float64, bool) {
		v := r.S(width)
		return float64(float64(v)*unit) * rangeMS, v != -1<<(width-1)
	}
	for i := range c {
		c[i].code, c[i].hasCode = fine(f.code, f.codeUnit)
	}
	for i := range c {
		c[i].phase, c[i].hasPhase = fine(f.phase, f.phaseUnit)
	}
	for i := range c {
		c[i].lock = r.Int(f.lock)
	}
	for i := range c {
		c[i].half = r.Bool()
	}
	for i := range c {
		c[i].cnr = r.Unsigned(f.cnr) * f.cnrUnit
	}
	if f.rate {
		for i := range c {
			v := r.S(15)
			c[i].rate, c[i].hasR = float64(v)*0.0001, v != -1<<14
		}
	}

	codes, index := d.msmIndex(sys, sigs)
	k := 0
	for i, prn := range sats {
		switch sys {
		case gnss.QZSS:
			prn += 192
		case gnss.SBAS:
			prn += 119
		}
		sat := gnss.NewSat(sys, prn)
		var o *gnss.Observation
		fcn := 0
		if sat != 0 {
			o = d.add(sat)
			if sys == gnss.GLONASS {
				fcn = d.gloChannel(prn, ext[i])
			}
		}
		for j, code := range codes {
			if !has(i, j) {
				continue
			}
			v := c[k]
			k++
			if o == nil || index[j] < 0 {
				continue
			}
			freq := 0.0
			if fcn != unknown {
				freq = gnss.Frequency(sys, code, fcn)
			}
			s := &o.Signal[index[j]]
			if rng[i] != 0 && v.hasCode {
				s.Range = rng[i] + v.code
			}
			if rng[i] != 0 && v.hasPhase {
				s.Phase = (rng[i] + v.phase) * freq / coord.C
			}
			if v.hasR {
				s.Doppler = float32(-(rate[i] + v.rate) * freq / coord.C)
			}
			s.LLI = d.slip(sat, index[j], v.lock)
			if v.half {
				// MALIB はビット和でなく足し算をするため、両方が立つと別の値(4)になる。
				s.LLI |= gnss.LLISlip | gnss.LLIHalfCycle
			}
			s.SNR, s.Code = uint16(v.cnr/0.001+0.5), code
		}
	}
	d.obsDone = !sync
	return finished(sync)
}

// gloChannel は、GLONASS のチャンネルを、拡張情報、暦、前の観測の順に探す。
func (d *Decoder) gloChannel(slot, ext int) int {
	if ext <= 13 {
		if d.channel[slot-1] == 0 {
			d.channel[slot-1] = ext - 7 + 8
		}
		return ext - 7
	}
	if g := d.glo[slot]; g != nil {
		return g.FCN
	}
	if c := d.channel[slot-1]; c > 0 {
		return c - 8
	}
	return unknown
}

// msmIndex は、信号ごとの観測コードと Observation.Signal の添字を決める。同じ周波数の
// 信号が複数あれば、優先度の高いものを先頭に、残りを追加の信号に置く。-1 は使わない信号。
func (d *Decoder) msmIndex(sys gnss.System, sigs []int) ([]gnss.Code, []int) {
	codes, index := make([]gnss.Code, len(sigs)), make([]int, len(sigs))
	var best, pri [gnss.NumFreq]int // 周波数ごとの、選んだ信号+1 と優先度
	extra := make([]bool, len(sigs))
	table := msmSignals[sys]
	for i, s := range sigs {
		codes[i], index[i] = gnss.ParseCode(table[s]), -1
		if codes[i] == 0 {
			continue
		}
		b := gnss.BandIndex(sys, codes[i].Band())
		if index[i] = b; b < 0 {
			continue
		}
		if p := gnss.CodePriority(sys, codes[i], d.opt.Codes); p > pri[b] {
			if best[b] > 0 {
				extra[best[b]-1] = true
			}
			pri[b], best[b] = p, i+1
		} else {
			extra[i] = true
		}
	}
	next := gnss.NumFreq
	for i := range sigs {
		if extra[i] {
			if index[i] = -1; next < gnss.NumSignals {
				index[i] = next
				next++
			}
		}
	}
	return codes, index
}
