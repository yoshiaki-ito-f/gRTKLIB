package binex

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const (
	semicircle = 3.1415926535898       // 半円(rad)。IS-GPS-200 の値
	p2m31      = 4.656612873077393e-10 // 2^-31
	bdtOffset  = 14.0                  // GPS 時刻と BeiDou 時刻の差(s)
	bdtWeek    = 1356                  // GPS の週番号と BeiDou の週番号の差
	navicWeek  = 1024                  // GPS の週番号と NavIC の週番号の差
)

// ephForm は、軌道要素の形の放送暦の、種類ごとの違い。
type ephForm struct {
	sys    gnss.System
	size   int // 副番号を除いた本文の長さ(バイト)
	prnAdd int
	hasToc bool
}

// ephForms の添字は 0x01 の副番号。
var ephForms = map[int]ephForm{
	0x01: {gnss.GPS, 127, 1, false},
	0x04: {gnss.Galileo, 127, 1, false},
	0x05: {gnss.BeiDou, 117, 0, true},
	0x06: {gnss.QZSS, 127, 0, false},
	0x07: {gnss.NavIC, 114, 0, true},
	0x14: {gnss.Galileo, 135, 1, true},
}

// ephemeris は、GLONASS と SBAS を除く放送暦を読む。Toc の無い種類では、MALIB と同じく
// Toe を使う。BeiDou は Toc があるが、MALIB にそろえて Toe を使う。
func (d *Decoder) ephemeris(r *reader, sub int) decode.Event {
	f := ephForms[sub]
	if r.Left() < f.size*8 {
		return decode.Invalid
	}
	e := new(navstore.Ephemeris)
	prn := r.Int(8) + f.prnAdd
	e.Week = r.Int(16)
	tow := r.Signed(32)
	toc := 0.0
	if f.hasToc {
		toc = r.Signed(32)
	}
	e.Toes = r.Signed(32)
	if !f.hasToc {
		toc = e.Toes
	}
	switch f.sys {
	case gnss.GPS, gnss.QZSS:
		e.TGD[0], e.IODC = r.f32(), int(r.S(32))
		e.F2, e.F1, e.F0 = r.f32(), r.f32(), r.f32()
		e.IODE = int(r.S(32))
	case gnss.Galileo:
		e.TGD[0], e.TGD[1], e.IODE = r.f32(), r.f32(), int(r.S(32)) // E5a と E1、E5b と E1
		e.F2, e.F1 = r.f32(), r.f32()
		if sub == 0x14 {
			e.F0 = r.f64()
		} else {
			e.F0 = r.f32()
		}
		e.IODC = e.IODE
	default:
		e.F2, e.F1, e.F0 = r.f32(), r.f32(), r.f32()
	}
	e.DeltaN = r.f32() * semicircle
	e.M0, e.E = r.f64(), r.f64()
	sqrtA := r.f64()
	e.A = sqrtA * sqrtA
	e.Cic, e.Crc, e.Cis, e.Crs, e.Cuc, e.Cus = r.f32(), r.f32(), r.f32(), r.f32(), r.f32(), r.f32()
	e.OMG0, e.Omega, e.I0 = r.f64(), r.f64(), r.f64()
	e.OMGDot, e.IDot = r.f32()*semicircle, r.f32()*semicircle

	same := func(o *navstore.Ephemeris) bool { return o.IODE == e.IODE && o.IODC == e.IODC }
	sameTime := func(o *navstore.Ephemeris) bool {
		return o.IODE == e.IODE && math.Abs(o.Toe.Sub(e.Toe)) < 1 && math.Abs(o.Toc.Sub(e.Toc)) < 1
	}
	week, offset, set := e.Week, 0.0, 0
	switch f.sys {
	case gnss.GPS:
		e.SVA = navstore.URAIndex(r.f32() * 0.1)
		e.SVH = r.Int(16)
		flag := r.Int(16)
		e.Fit, e.Flag, e.Code = float64(flag&0xFF), flag>>8&1, flag>>9&3
	case gnss.QZSS:
		e.SVA = navstore.URAIndex(r.f32() * 0.1)
		e.SVH = r.Int(16)
		if r.Int(16)&1 == 0 { // 0 は2時間、1 はそれより長い
			e.Fit = 2
		}
		e.Code = 2
	case gnss.Galileo:
		e.SVA = sisaIndex(r.f32())
		e.SVH, e.Code = r.Int(16), r.Int(16)
		if e.Code&navstore.GalileoFNAV != 0 {
			e.Type, set = 1, 1
		}
		if set == 0 && d.has("-GALFNAV") && !d.has("-GALINAV") || set == 1 && d.has("-GALINAV") {
			return decode.None
		}
		same = sameTime
	case gnss.BeiDou:
		flag1, flag2 := r.Int(16), r.Int(32)
		e.SVH, e.IODC, e.IODE, e.Flag = flag1&1, flag1>>1&0x1F, flag1>>6&0x1F, flag1>>11&7
		e.SVA, e.Code = flag2&0xF, flag2>>25&0x7F
		e.TGD[0], e.TGD[1] = bdsTGD(flag2>>4), bdsTGD(flag2>>14)
		if prn < 6 || prn > 58 {
			e.Type = 1
		}
		week, offset, toc = week+bdtWeek, bdtOffset, e.Toes
		same = func(o *navstore.Ephemeris) bool { return math.Abs(o.Toe.Sub(e.Toe)) < 1 }
	case gnss.NavIC:
		flag, iodec := r.Int(8), r.Int(16)
		e.SVA, e.SVH = flag&0xF, flag>>4&1<<1|flag>>5&1
		e.IODE = iodec & 0xFF
		e.IODC = e.IODE
		e.TGD[0] = float64(int8(iodec>>8)) * p2m31
		week += navicWeek
		e.Week = week
		same = sameTime
	}
	if e.Sat = gnss.NewSat(f.sys, prn); e.Sat == 0 {
		return decode.Invalid
	}
	e.Toe = gtime.FromGPS(week, e.Toes+offset)
	e.Toc = gtime.FromGPS(week, toc+offset)
	if f.sys == gnss.NavIC {
		e.Toc = decode.AdjustWeek(e.Toe, toc)
	}
	e.Ttr = decode.AdjustWeek(e.Toe, tow+offset)
	if old := d.eph[set][e.Sat]; old != nil && !d.has("-EPHALL") && same(old) {
		return decode.None
	}
	d.eph[set][e.Sat] = e
	d.lastEph, d.lastGLO = e, nil
	return decode.Ephemeris
}

// sisaIndex は、Galileo の精度を SISA の番号に直す。負の値は、番号そのものを表す。
func sisaIndex(v float64) int {
	switch {
	case v <= -1 && v > -257:
		return int(-v) - 1
	case v >= 0 && v < 0.5:
		return int(v / 0.01)
	case v >= 0.5 && v < 1:
		return int((v-0.5)/0.02) + 50
	case v >= 1 && v < 2:
		return int((v-1)/0.04) + 75
	case v >= 2 && v <= 6:
		return int((v-2)/0.16) + 100
	}
	return 255
}

// bdsTGD は、10ビットの群遅延(0.1 ns 単位)を秒に直す。負の値は、MALIB と同じく
// 1の補数として読む。
func bdsTGD(v int) float64 {
	if v&0x200 != 0 {
		return -1e-10 * float64(^v&0x1FF)
	}
	return 1e-10 * float64(v&0x1FF)
}

// adjustDay は、日内の秒 tod を、t に最も近い日の時刻に直す。
func adjustDay(t gtime.Time, tod float64) gtime.Time {
	c := t.Calendar()
	now := float64(c.Hour)*3600 + float64(c.Min)*60 + c.Sec
	if tod < now-43200 {
		tod += 86400
	} else if tod > now+43200 {
		tod -= 86400
	}
	return gtime.Date(c.Year, c.Month, c.Day, 0, 0, 0).Add(tod)
}

// stateVector は、km 単位の位置、速度、加速度を読む。
func (r *reader) stateVector() (pos, vel, acc [3]float64) {
	for i := range pos {
		pos[i], vel[i], acc[i] = r.f64()*1e3, r.f64()*1e3, r.f64()*1e3
	}
	return
}

func (d *Decoder) glonass(r *reader) decode.Event {
	if r.Left() < 119*8 {
		return decode.Invalid
	}
	g := new(navstore.GLOEphemeris)
	slot := r.Int(8) + 1
	r.Skip(16) // 日の番号
	tod := r.Unsigned(32)
	g.TauN, g.GammaN = -r.f64(), r.f64()
	tof := r.Unsigned(32)
	g.Pos, g.Vel, g.Acc = r.stateVector()
	g.SVH, g.FCN, g.Age = r.Int(8)&7, int(r.S(8)), r.Int(8)
	r.Skip(8 + 64) // うるう秒と、GPS 時刻との差
	g.DTauN = r.f64()
	if g.Sat = gnss.NewSat(gnss.GLONASS, slot); g.Sat == 0 {
		return decode.Invalid
	}
	if d.time.IsZero() { // 日が決まらない
		return decode.None
	}
	// 暦の時刻はモスクワ時の日内の秒。
	g.Toe = gtime.UTCToGPS(adjustDay(d.time, tod-10800))
	g.Tof = gtime.UTCToGPS(adjustDay(d.time, tof-10800))
	g.IODE = int(math.Mod(tod, 86400)/900 + 0.5)
	if o := d.glo[slot]; o != nil && !d.has("-EPHALL") && math.Abs(g.Toe.Sub(o.Toe)) < 1 && g.SVH == o.SVH {
		return decode.None
	}
	d.glo[slot] = g
	d.lastEph, d.lastGLO = nil, g
	return decode.Ephemeris
}

// SBASEphemeris は、最後に解読した SBAS の放送暦を返す。直前の暦が SBAS でなければ nil。
func (d *Decoder) SBASEphemeris() *navstore.SBASEphemeris {
	if d.lastEph != nil || d.lastGLO != nil {
		return nil
	}
	return d.lastSBAS
}

func (d *Decoder) sbasEph(r *reader) decode.Event {
	if r.Left() < 98*8 {
		return decode.Invalid
	}
	e := new(navstore.SBASEphemeris)
	prn, week, tow := r.Int(8), r.Int(16), r.Unsigned(32)
	e.Af0 = r.f64()
	r.Skip(32) // 日内の秒
	tof := r.Unsigned(32)
	e.Pos, e.Vel, e.Acc = r.stateVector()
	e.SVH, e.SVA = r.Int(8), r.Int(8)
	if e.Sat = gnss.NewSat(gnss.SBAS, prn); e.Sat == 0 {
		return decode.Invalid
	}
	e.T0 = gtime.FromGPS(week, tow)
	e.Tof = decode.AdjustWeek(e.T0, tof)
	if o := d.sbas[e.Sat]; o != nil && !d.has("-EPHALL") && math.Abs(o.T0.Sub(e.T0)) < 1 && o.SVA == e.SVA {
		return decode.None
	}
	d.sbas[e.Sat] = e
	d.lastEph, d.lastGLO, d.lastSBAS = nil, nil, e
	return decode.Ephemeris
}
