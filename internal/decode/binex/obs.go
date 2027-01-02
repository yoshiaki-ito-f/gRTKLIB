package binex

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

// systems は、0x7f-05 の系の番号の対応。
var systems = [...]gnss.System{gnss.GPS, gnss.GLONASS, gnss.SBAS, gnss.Galileo, gnss.BeiDou, gnss.QZSS, gnss.NavIC}

// signals は、0x7f-05 の信号番号(0〜31)と観測コードの対応。空は未定義。
var signals = map[gnss.System][]string{
	gnss.GPS: {"1C", "1C", "1P", "1W", "1Y", "1M", "1L", "1N", "1S", "1X", "2W", "2C", "2D", "2S", "2L", "2X",
		"2P", "2W", "2Y", "2M", "2N", "", "", "5X", "5I", "5Q", "5X"},
	gnss.GLONASS: {"1C", "1C", "1P", "", "", "4A", "4B", "4X", "", "", "2C", "2C", "2P", "3X", "3I", "3Q",
		"3X", "", "", "6X", "6A", "6B", "6X"},
	gnss.Galileo: {"1C", "1A", "1B", "1C", "1X", "1Z", "5X", "5I", "5Q", "5X", "7X", "7I", "7Q", "7X", "8X", "8I",
		"8Q", "8X", "6X", "6A", "6B", "6C", "6X", "6Z"},
	gnss.SBAS: {"1C", "1C", "", "", "", "", "5X", "5I", "5Q", "5X"},
	gnss.BeiDou: {"2X", "2I", "2Q", "2X", "7X", "7I", "7Q", "7X", "6X", "6I", "6Q", "6X", "1X", "1D", "1P", "1X",
		"5X", "5D", "5P", "5X", "1S", "1L", "1Z", "7D", "7P", "7Z", "8D", "8P", "8X", "6D", "6P", "6Z"},
	gnss.QZSS: {"1C", "1C", "1S", "1L", "1X", "", "", "2X", "2S", "2L", "2X", "", "", "5X", "5I", "5Q",
		"5X", "", "", "6X", "6S", "6L", "6X", "6E", "6Z", "5D", "5P", "5Z", "", "", "1Z", "1B"},
	gnss.NavIC: {"5X", "5A", "5B", "5C", "5X", "9X", "9A", "9B", "9C", "9X"},
}

// signalCodes は、signals を Code に直したもの。
var signalCodes = func() map[gnss.System][32]gnss.Code {
	m := map[gnss.System][32]gnss.Code{}
	for sys, names := range signals {
		var c [32]gnss.Code
		for i, n := range names {
			c[i] = gnss.ParseCode(n)
		}
		m[sys] = c
	}
	return m
}()

// noChannel は、GLONASS の周波数チャンネルが分からないことを表す。
const noChannel = -10

// observation は、Trimble NetR8 の観測(0x7f-05)を読む。
func (d *Decoder) observation(r *reader) decode.Event {
	d.obs = d.obs[:0]
	flag := r.Int(8)
	if flag&0x80 != 0 { // 受信機時計のずれ
		r.Skip(24)
	}
	if flag&0x40 != 0 { // 系ごとの時刻のずれ
		r.Skip(r.Int(4)*32 + 4)
	}
	for range flag&0x3F + 1 {
		prn := r.Int(8)
		r.Skip(1)
		n, sys := r.Int(3), r.Int(4)
		var sat gnss.Sat
		if sys < len(systems) {
			sat = gnss.NewSat(systems[sys], prn)
		}
		o := gnss.Observation{Time: d.time, Sat: sat}
		d.signals(r, n, &o)
		if r.Left() < 0 {
			return decode.Invalid
		}
		if sat != 0 && len(d.obs) < maxObs {
			d.obs = append(d.obs, o)
		}
	}
	if len(d.obs) == 0 {
		return decode.None
	}
	return decode.Observation
}

// signals は、1衛星の n 個の信号を読む。
func (d *Decoder) signals(r *reader, n int, o *gnss.Observation) {
	sys, prn := o.Sat.System(), o.Sat.PRN()
	codes, fcn := signalCodes[sys], noChannel
	var s [7]gnss.Signal
	var first float64 // 先頭の信号の擬似距離
	for i := range n {
		more := r.Bool()
		r.Skip(1)
		if r.Bool() {
			s[i].LLI = gnss.LLISlip
		}
		s[i].Code = codes[r.Int(5)]
		var flags [4]int
		for j := 0; more && j < 4; j++ {
			v := r.Int(8)
			flags[v&3] = v & 0x7F
			more = v&0x80 != 0
		}
		if sys == gnss.GLONASS {
			if f := flags[2]; f != 0 {
				fcn = f >> 2 & 0xF // 4ビットの2の補数
				if fcn >= 8 {
					fcn -= 16
				}
				if d.channel[prn-1] == 0 {
					d.channel[prn-1] = fcn + 8
				}
			} else if g := d.glo[prn]; g != nil {
				fcn = g.FCN
			} else if c := d.shared[prn-1]; c > 0 {
				fcn = c - 8
			}
		}
		wide, unit := flags[0]&0x40 != 0, 0.00002 // 位相の刻み(m)
		if flags[0]&0x20 != 0 {
			unit = 0.0001
		}
		cnr := r.Unsigned(8) * 0.4
		fine := func() { cnr += r.Signed(2) * 0.1 }
		switch {
		case i == 0:
			fine()
			first = float64(r.Unsigned(32)*0.064) + float64(r.Unsigned(6)*0.001)
			s[i].Range = first
		case wide:
			fine()
			r.Skip(2)
			s[i].Range = first + float64(r.Signed(20)*0.001)
		default:
			s[i].Range = first + float64(r.Signed(16)*0.001)
		}
		var phase float64 // m
		if wide {
			phase = s[i].Range + float64(r.Signed(24)*unit)
		} else {
			fine()
			phase = s[i].Range + float64(r.Signed(22)*unit)
		}
		s[i].Phase = phase * gnss.Frequency(sys, s[i].Code, fcn) / coord.C
		if flags[0]&0x04 != 0 {
			s[i].Doppler = float32(r.Signed(24) / 256)
		}
		if flags[0]&0x08 != 0 { // スリップの回数
			if flags[0]&0x10 != 0 {
				r.Skip(16)
			} else {
				r.Skip(8)
			}
		}
		s[i].SNR = uint16(int(cnr/0.001 + 0.5))
	}
	d.place(sys, s[:n], o)
}

// place は、周波数ごとに優先度の最も高い信号を先頭に、残りを追加の信号に置く。
func (d *Decoder) place(sys gnss.System, s []gnss.Signal, o *gnss.Observation) {
	var best [gnss.NumFreq]int // 選んだ信号+1
	var pri [7]int
	for i := range s {
		b := gnss.BandIndex(sys, s[i].Code.Band())
		if b < 0 {
			continue
		}
		pri[i] = gnss.CodePriority(sys, s[i].Code, d.opt.Codes)
		if k := best[b]; k == 0 || pri[i] > pri[k-1] {
			best[b] = i + 1
		}
	}
	var used [7]bool
	for b, k := range best {
		if k > 0 {
			o.Signal[b], used[k-1] = s[k-1], true
		}
	}
	next := gnss.NumFreq
	for i := range s {
		if !used[i] && next < gnss.NumSignals {
			o.Signal[next] = s[i]
			next++
		}
	}
}
