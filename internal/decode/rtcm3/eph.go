package rtcm3

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// 値の刻み。MALIB と最終桁までそろえるため、2のべきも同じ10進の値で書く。
const (
	p2m5  = 0.03125
	p2m6  = 0.015625
	p2m11 = 4.882812500000000e-04
	p2m19 = 1.907348632812500e-06
	p2m20 = 9.536743164062500e-07
	p2m28 = 3.725290298461914e-09
	p2m29 = 1.862645149230957e-09
	p2m30 = 9.313225746154785e-10
	p2m31 = 4.656612873077393e-10
	p2m32 = 2.328306436538696e-10
	p2m33 = 1.164153218269348e-10
	p2m34 = 5.820766091346740e-11
	p2m40 = 9.094947017729280e-13
	p2m41 = 4.547473508864641e-13
	p2m43 = 1.136868377216160e-13
	p2m46 = 1.421085471520200e-14
	p2m50 = 8.881784197001252e-16
	p2m55 = 2.775557561562891e-17
	p2m59 = 1.734723475976810e-18
	p2m66 = 1.355252715606880e-20

	semicircle = 3.1415926535898 // 半円(rad)。IS-GPS-200 の値
)

// angle は、半円単位の n ビットの値を rad で読む。
func angle(r *bits.Reader, n int, unit float64) float64 {
	return float64(r.Signed(n)*unit) * semicircle
}

func sqrtA(r *bits.Reader) float64 {
	v := r.Unsigned(32) * p2m19
	return v * v
}

// orbit は、GPS、QZSS、Galileo、BeiDou に共通の、Crs から OMGDot までを読む。
// harmonic は調和補正項、toeBits と toeUnit は Toe の書き方。
func orbit(r *bits.Reader, e *navstore.Ephemeris, harmonic int, angUnit, lenUnit float64, toeBits int, toeUnit float64) {
	e.Crs = r.Signed(harmonic) * lenUnit
	e.DeltaN = angle(r, 16, p2m43)
	e.M0 = angle(r, 32, p2m31)
	e.Cuc = r.Signed(harmonic) * angUnit
	e.E = r.Unsigned(32) * p2m33
	e.Cus = r.Signed(harmonic) * angUnit
	e.A = sqrtA(r)
	e.Toes = r.Unsigned(toeBits) * toeUnit
	e.Cic = r.Signed(harmonic) * angUnit
	e.OMG0 = angle(r, 32, p2m31)
	e.Cis = r.Signed(harmonic) * angUnit
	e.I0 = angle(r, 32, p2m31)
	e.Crc = r.Signed(harmonic) * lenUnit
	e.Omega = angle(r, 32, p2m31)
	e.OMGDot = angle(r, 24, p2m43)
}

// store は、時刻を決めて暦を保管し、前と同じ暦なら None を返す。
func (d *Decoder) store(e *navstore.Ephemeris, toc float64, set int, at func(week int, tow float64) gtime.Time,
	same func(old *navstore.Ephemeris) bool) decode.Event {
	d.ensureTime()
	if tt := at(e.Week, e.Toes).Sub(d.time); tt < -halfWeek {
		e.Week++
	} else if tt >= halfWeek {
		e.Week--
	}
	e.Toe, e.Toc, e.Ttr = at(e.Week, e.Toes), at(e.Week, toc), d.time
	if old := d.eph[set][e.Sat]; old != nil && !d.has("-EPHALL") && same(old) {
		return decode.None
	}
	d.eph[set][e.Sat] = e
	d.lastEph, d.lastGLO = e, nil
	return decode.Ephemeris
}

func (d *Decoder) gpsWeek(w int) int { return gtime.AdjustGPSWeek(w, d.opt.Now()) }

func (d *Decoder) gps(r *bits.Reader) decode.Event {
	if r.Left() < 476 {
		return decode.Invalid
	}
	e := new(navstore.Ephemeris)
	prn, week := r.Int(6), r.Int(10)
	e.SVA, e.Code = r.Int(4), r.Int(2)
	e.IDot = angle(r, 14, p2m43)
	e.IODE = r.Int(8)
	toc := r.Unsigned(16) * 16
	e.F2, e.F1, e.F0 = r.Signed(8)*p2m55, r.Signed(16)*p2m43, r.Signed(22)*p2m31
	e.IODC = r.Int(10)
	orbit(r, e, 16, p2m29, p2m5, 16, 16)
	e.TGD[0] = r.Signed(8) * p2m31
	e.SVH, e.Flag = r.Int(6), r.Int(1)
	if !r.Bool() { // 0 は4時間、1 はそれより長い
		e.Fit = 4
	}
	if e.Sat = gnss.NewSat(gnss.GPS, prn); e.Sat == 0 { // 40 以上は SBAS で、軌道要素の形ではない
		return decode.Invalid
	}
	e.Week = d.gpsWeek(week)
	return d.store(e, toc, 0, gtime.FromGPS, func(o *navstore.Ephemeris) bool { return o.IODE == e.IODE })
}

func (d *Decoder) qzss(r *bits.Reader) decode.Event {
	if r.Left() < 473 {
		return decode.Invalid
	}
	e := new(navstore.Ephemeris)
	prn := r.Int(4) + 192
	toc := r.Unsigned(16) * 16
	e.F2, e.F1, e.F0 = r.Signed(8)*p2m55, r.Signed(16)*p2m43, r.Signed(22)*p2m31
	e.IODE = r.Int(8)
	orbit(r, e, 16, p2m29, p2m5, 16, 16)
	e.IDot = angle(r, 14, p2m43)
	e.Code = r.Int(2)
	week := r.Int(10)
	e.SVA, e.SVH = r.Int(4), r.Int(6)
	e.TGD[0] = r.Signed(8) * p2m31
	e.IODC, e.Flag = r.Int(10), 1
	if !r.Bool() { // 0 は2時間、1 はそれより長い
		e.Fit = 2
	}
	if e.Sat = gnss.NewSat(gnss.QZSS, prn); e.Sat == 0 {
		return decode.Invalid
	}
	e.Week = d.gpsWeek(week)
	return d.store(e, toc, 0, gtime.FromGPS, func(o *navstore.Ephemeris) bool { return o.IODE == e.IODE && o.IODC == e.IODC })
}

func (d *Decoder) galileo(r *bits.Reader, fnav bool) decode.Event {
	if (fnav && d.has("-GALINAV")) || (!fnav && d.has("-GALFNAV")) {
		return decode.None
	}
	if r.Left() < 484 || (!fnav && r.Left() < 492) {
		return decode.Invalid
	}
	e := new(navstore.Ephemeris)
	prn, week := r.Int(6), r.Int(12)
	e.IODE, e.SVA = r.Int(10), r.Int(8)
	e.IDot = angle(r, 14, p2m43)
	toc := r.Unsigned(14) * 60
	e.F2, e.F1, e.F0 = r.Signed(6)*p2m59, r.Signed(21)*p2m46, r.Signed(31)*p2m34
	orbit(r, e, 16, p2m29, p2m5, 14, 60)
	e.TGD[0] = r.Signed(10) * p2m32 // E5a と E1
	set := 0
	if fnav {
		hs, dvs := r.Int(2), r.Int(1)
		e.SVH = hs<<4 | dvs<<3
		e.Type, e.Code, set = 1, 1<<1|navstore.GalileoFNAV, 1
	} else {
		e.TGD[1] = r.Signed(10) * p2m32 // E5b と E1
		hs5, dvs5, hs1, dvs1 := r.Int(2), r.Int(1), r.Int(2), r.Int(1)
		e.SVH = hs5<<7 | dvs5<<6 | hs1<<1 | dvs1
		e.Code = 1<<0 | 1<<2 | navstore.GalileoINAV
	}
	e.IODC = e.IODE
	if e.Sat = gnss.NewSat(gnss.Galileo, prn); e.Sat == 0 {
		return decode.Invalid
	}
	e.Week = week + 1024 // Galileo の週を GPS の週にそろえる
	return d.store(e, toc, set, gtime.FromGPS, func(o *navstore.Ephemeris) bool { return o.IODE == e.IODE })
}

func (d *Decoder) beidou(r *bits.Reader) decode.Event {
	if r.Left() < 499 {
		return decode.Invalid
	}
	e := new(navstore.Ephemeris)
	prn, week := r.Int(6), r.Int(13)
	e.SVA = r.Int(4)
	e.IDot = angle(r, 14, p2m43)
	e.IODE = r.Int(5)
	toc := r.Unsigned(17) * 8
	e.F2, e.F1, e.F0 = r.Signed(11)*p2m66, r.Signed(22)*p2m50, r.Signed(24)*p2m33
	e.IODC = r.Int(5)
	orbit(r, e, 18, p2m31, p2m6, 17, 8)
	e.TGD[0], e.TGD[1] = r.Signed(10)*1e-10, r.Signed(10)*1e-10
	e.SVH = r.Int(1)
	if e.Sat = gnss.NewSat(gnss.BeiDou, prn); e.Sat == 0 {
		return decode.Invalid
	}
	if prn < 6 || prn > 58 {
		e.Type = 1
	}
	now, _ := gtime.GPSToBDT(d.opt.Now()).BeiDou()
	e.Week = week + (max(now, 1)-week+512)/1024*1024
	at := func(week int, tow float64) gtime.Time { return gtime.BDTToGPS(gtime.FromBeiDou(week, tow)) }
	return d.store(e, toc, 0, at, func(o *navstore.Ephemeris) bool {
		return o.Toe.Sub(e.Toe) == 0 && o.IODE == e.IODE && o.IODC == e.IODC
	})
}

func (d *Decoder) navic(r *bits.Reader) decode.Event {
	if r.Left() < 470 {
		return decode.Invalid
	}
	e := new(navstore.Ephemeris)
	prn, week := r.Int(6), r.Int(10)
	e.F0, e.F1, e.F2 = r.Signed(22)*p2m31, r.Signed(16)*p2m43, r.Signed(8)*p2m55
	e.SVA = r.Int(4)
	toc := r.Unsigned(16) * 16
	e.TGD[0] = r.Signed(8) * p2m31
	e.DeltaN = angle(r, 22, p2m41)
	e.IODE = r.Int(8)
	r.Skip(10)
	e.SVH = r.Int(2)
	e.Cuc, e.Cus = r.Signed(15)*p2m28, r.Signed(15)*p2m28
	e.Cic, e.Cis = r.Signed(15)*p2m28, r.Signed(15)*p2m28
	e.Crc, e.Crs = r.Signed(15)*0.0625, r.Signed(15)*0.0625
	e.IDot = angle(r, 14, p2m43)
	e.M0 = angle(r, 32, p2m31)
	e.Toes = r.Unsigned(16) * 16
	e.E = r.Unsigned(32) * p2m33
	e.A = sqrtA(r)
	e.OMG0, e.Omega = angle(r, 32, p2m31), angle(r, 32, p2m31)
	e.OMGDot = angle(r, 22, p2m41)
	e.I0 = angle(r, 32, p2m31)
	e.IODC = e.IODE
	if e.Sat = gnss.NewSat(gnss.NavIC, prn); e.Sat == 0 {
		return decode.Invalid
	}
	e.Week = d.gpsWeek(week)
	return d.store(e, toc, 0, gtime.FromGPS, func(o *navstore.Ephemeris) bool { return o.IODE == e.IODE })
}

func (d *Decoder) glonass(r *bits.Reader) decode.Event {
	if r.Left() < 348 {
		return decode.Invalid
	}
	g := new(navstore.GLOEphemeris)
	slot := r.Int(6)
	g.FCN = r.Int(5) - 7
	cn, cnValid, p1 := r.Int(1), r.Int(1), r.Int(2)
	h, m, s := r.Unsigned(5), r.Unsigned(6), r.Unsigned(1)*30
	bn, p2, tb := r.Int(1), r.Int(1), r.Int(7)
	for i := range 3 {
		g.Vel[i] = float64(r.SignMag(24)*p2m20) * 1e3
		g.Pos[i] = float64(r.SignMag(27)*p2m11) * 1e3
		g.Acc[i] = float64(r.SignMag(5)*p2m30) * 1e3
	}
	p3 := r.Int(1)
	g.GammaN = r.SignMag(11) * p2m40
	p, ln := r.Int(2), r.Int(1)
	g.TauN, g.DTauN = r.SignMag(22)*p2m30, r.SignMag(5)*p2m30
	g.Age = r.Int(5)
	p4 := r.Int(1)
	g.SVA = r.Int(4)
	r.Skip(11)
	kind := r.Int(2)
	if g.Sat = gnss.NewSat(gnss.GLONASS, slot); g.Sat == 0 {
		return decode.Invalid
	}
	g.SVH = ln<<3 | cnValid<<2 | cn<<1 | bn
	g.Flags = kind<<7 | p4<<6 | p3<<5 | p2<<4 | p1<<2 | p
	g.IODE = tb
	d.ensureTime()
	w, tow := gtime.GPSToUTC(d.time).GPS()
	tod := math.Mod(tow, day)
	// at は、モスクワ時の日内の秒を、いまに近い日の時刻に直す。
	at := func(t float64) gtime.Time {
		if t -= 10800; t < tod-day/2 {
			t += day
		} else if t > tod+day/2 {
			t -= day
		}
		return gtime.UTCToGPS(gtime.FromGPS(w, tow-tod+t))
	}
	g.Tof, g.Toe = at(h*3600+m*60+s), at(float64(tb)*900)
	if old := d.glo[slot]; old != nil && !d.has("-EPHALL") && math.Abs(g.Toe.Sub(old.Toe)) < 1 && g.SVH == old.SVH {
		return decode.None
	}
	d.glo[slot] = g
	d.lastEph, d.lastGLO = nil, g
	return decode.Ephemeris
}
