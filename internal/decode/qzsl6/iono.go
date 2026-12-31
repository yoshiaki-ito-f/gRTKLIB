package qzsl6

import (
	"cmp"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// 広域電離層補正のメッセージの種類。
const (
	ionoCoverage   = 1
	ionoCorrection = 2
)

// maxIonoFrames は、つなげるデータ部の数の上限。補正の長さ(16ビット)と区域の数から決まる。
const maxIonoFrames = (75+31*45+65535)/dataBits + 1

// ionoSystems は、衛星の並ぶ順の系と、衛星番号に足す値。
var ionoSystems = [...]struct {
	sys  gnss.System
	base int
}{{gnss.GPS, 0}, {gnss.GLONASS, 0}, {gnss.Galileo, 0}, {gnss.BeiDou, 0}, {gnss.QZSS, 192}}

// iono は、L6D の1つの衛星の信号の解読状態。
type iono struct {
	assembler
	time     gtime.Time
	facility int
	hour     int // 範囲のメッセージの時刻を1時間単位に切り捨てた週内の秒。負なら未着
	epoch    int
	iod      int
}

// iono は、L6D のデータ部を1つ加え、そろえば解読する。
//
// 8個以上のデータ部をつなげるとき、MALIB は書き込む位置を誤る。ここでは正しくつなげる。
func (d *Decoder) iono(h header, r bits.Reader) decode.Event {
	if h.prn != 200 && h.prn != 201 {
		return decode.Invalid
	}
	m := &d.d[h.prn-200]
	if h.alert && !d.has("-IGNORE_MIONO_ALERT") {
		return decode.Invalid
	}
	if prn, ok := d.prnOption("-MIONO_PRN"); ok && prn != h.prn {
		return decode.Invalid
	}
	if h.first {
		m.frames = 0
	}
	if m.frames <= 0 {
		if r.Peek(0, 12) != ionoCoverage {
			return decode.None
		}
		length, areas := int(r.Peek(54, 16)), int(r.Peek(70, 5))
		m.start(min((75+areas*45+length)/dataBits+1, maxIonoFrames))
	}
	if !m.add(r) {
		return decode.None
	}
	var region *navstore.Region
	b := bits.Reader{Buf: m.buf}
	last := 0 // 補正のメッセージの終わり
	for end := m.frame * dataBits; b.Pos < end; {
		number := b.U(12)
		b.Skip(4)
		switch number {
		case ionoCoverage:
			m.facility = h.facility
			region, last = d.coverage(m, &b)
		case ionoCorrection:
			if region == nil {
				return decode.None
			}
			d.correction(m, &b, region, sameStream(m.facility, h.facility))
		default:
			return decode.None
		}
		d.time = m.time
		if b.Pos >= last {
			break
		}
	}
	d.region = region
	return decode.Correction
}

// coverage は、領域と区域の範囲を読む。last は、続く補正のメッセージの終わりの位置。
func (d *Decoder) coverage(m *iono, b *bits.Reader) (r *navstore.Region, last int) {
	tow := b.Int(20)
	b.Skip(4 + 1) // 更新間隔、続きのメッセージの有無
	m.iod = b.Int(4)
	r = &navstore.Region{ID: b.Int(8), Alert: b.Bool()}
	length := b.Int(16)
	r.NumAreas = b.Int(5)
	m.hour, m.epoch = tow/3600*3600, tow%3600
	d.adjust(&m.time, tow)
	for range r.NumAreas {
		a := new(navstore.Area)
		r.Areas[b.Int(5)] = a
		if a.Circle = b.Bool(); a.Circle {
			a.Ref = [2]float64{b.Signed(15) * 0.01, b.Unsigned(16) * 0.01}
			a.Span[0] = b.Unsigned(8) * 10
		} else {
			a.Ref = [2]float64{b.Signed(11) * 0.1, b.Unsigned(12) * 0.1}
			a.Span = [2]float64{b.Unsigned(8) * 0.1, b.Unsigned(8) * 0.1}
		}
	}
	return r, b.Pos + length
}

// correction は、1つの区域の衛星ごとの補正を読む。
func (d *Decoder) correction(m *iono, b *bits.Reader, r *navstore.Region, apply bool) {
	epoch := b.Int(12)
	b.Skip(4 + 1)
	iod := b.Int(4)
	b.Skip(8) // 領域の番号
	number, kind := b.Int(5), b.Int(2)
	if m.epoch > epoch {
		epoch += 3600
	}
	d.adjust(&m.time, m.hour+epoch)
	apply = apply && m.iod == iod
	var count [len(ionoSystems)]int
	for i := range count {
		count[i] = b.Int(5)
	}
	// 係数ごとのビット数、値の刻み、使い始める多項式の種類。
	terms := [6]struct {
		bits, kind int
		unit       float64
	}{{14, 0, 0.05}, {12, 1, 0.02}, {12, 1, 0.02}, {10, 2, 0.02}, {8, 3, 0.005}, {8, 3, 0.005}}
	area := navstore.Area{Type: kind}
	if a := r.Areas[number]; a != nil {
		area = *a
		area.Type = kind
	}
	for i, n := range count {
		for range n {
			s := navstore.STEC{Time: m.time}
			s.Sat = gnss.NewSat(ionoSystems[i].sys, ionoSystems[i].base+b.Int(6))
			s.SQI = b.Int(6)
			valid := s.Sat != 0
			for k, t := range terms {
				if kind < t.kind {
					break
				}
				v := b.S(t.bits)
				if v == -1<<(t.bits-1) { // 値なし
					valid = false
				}
				s.Coef[k] = float64(v) * t.unit
			}
			if !valid {
				continue
			}
			if j := slices.IndexFunc(area.Sats, func(o navstore.STEC) bool { return o.Sat == s.Sat }); j >= 0 {
				area.Sats[j] = s
			} else {
				area.Sats = append(area.Sats, s)
			}
		}
	}
	if !apply {
		return
	}
	slices.SortFunc(area.Sats, func(a, b navstore.STEC) int { return cmp.Compare(a.Sat, b.Sat) })
	area.Valid = true
	r.Areas[number] = &area
}
