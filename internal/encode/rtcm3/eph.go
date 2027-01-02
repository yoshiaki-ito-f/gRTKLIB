package rtcm3

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// 値の刻み。RTKLIB と最終桁までそろえるため、2のべきも同じ10進の値で書く。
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

// ephemerisSystems は、軌道要素で表す暦のメッセージの系。
var ephemerisSystems = map[int]gnss.System{1019: gnss.GPS, 1041: gnss.NavIC, 1042: gnss.BeiDou, 63: gnss.BeiDou, 1044: gnss.QZSS,
	1045: gnss.Galileo, 1046: gnss.Galileo}

// EphemerisMessage は、暦 e を番号 msg のメッセージで送れるかどうかを返す。Galileo は、1045 が F/NAV、
// 1046 が I/NAV である。
func EphemerisMessage(msg int, e *navstore.Ephemeris) bool {
	sys, ok := ephemerisSystems[msg]
	return ok && e.Sat.System() == sys && (sys != gnss.Galileo || (msg == 1045) == (e.Type == 1))
}

func scaled(v, unit float64) int { return round(v / unit) }
func angle(v, unit float64) int  { return round(v / unit / semicircle) }

// orbit は、GPS、QZSS、Galileo、BeiDou に共通の、Crs から OMGDot までを書く。harmonic は調和補正項、
// toeBits と toeUnit は Toe の書き方。
func orbit(w *bits.Writer, e *navstore.Ephemeris, harmonic int, angUnit, lenUnit float64, toeBits int, toeUnit float64) {
	w.Put(harmonic, scaled(e.Crs, lenUnit), 16, angle(e.DeltaN, p2m43), 32, angle(e.M0, p2m31))
	w.Put(harmonic, scaled(e.Cuc, angUnit), 32, scaled(e.E, p2m33), harmonic, scaled(e.Cus, angUnit))
	w.Put(32, scaled(math.Sqrt(e.A), p2m19), toeBits, scaled(e.Toes, toeUnit))
	w.Put(harmonic, scaled(e.Cic, angUnit), 32, angle(e.OMG0, p2m31), harmonic, scaled(e.Cis, angUnit))
	w.Put(32, angle(e.I0, p2m31), harmonic, scaled(e.Crc, lenUnit), 32, angle(e.Omega, p2m31), 24, angle(e.OMGDot, p2m43))
}

// AppendEphemeris は、暦 e から番号 msg のメッセージを作って b に加える。EphemerisMessage が false なら、
// 何も加えない。
func (e *Encoder) AppendEphemeris(b []byte, msg int, eph *navstore.Ephemeris) []byte {
	if !EphemerisMessage(msg, eph) {
		return b
	}
	w := new(bits.Writer)
	w.Put(12, msg)
	prn := eph.Sat.PRN()
	_, toc := eph.Toc.GPS()
	f := func(unit0, unit1, unit2 float64) (f0, f1, f2 int) {
		return scaled(eph.F0, unit0), scaled(eph.F1, unit1), scaled(eph.F2, unit2)
	}
	idot := angle(eph.IDot, p2m43)
	switch msg {
	case 1019:
		f0, f1, f2 := f(p2m31, p2m43, p2m55)
		w.Put(6, prn, 10, eph.Week, 4, eph.SVA, 2, eph.Code, 14, idot, 8, eph.IODE, 16, scaled(toc, 16), 8, f2, 16, f1, 22, f0, 10, eph.IODC)
		orbit(w, eph, 16, p2m29, p2m5, 16, 16)
		w.Put(8, scaled(eph.TGD[0], p2m31), 6, eph.SVH, 1, eph.Flag, 1, flag(eph.Fit > 4))
	case 1044:
		f0, f1, f2 := f(p2m31, p2m43, p2m55)
		w.Put(4, prn-192, 16, scaled(toc, 16), 8, f2, 16, f1, 22, f0, 8, eph.IODE)
		orbit(w, eph, 16, p2m29, p2m5, 16, 16)
		w.Put(14, idot, 2, eph.Code, 10, eph.Week, 4, eph.SVA, 6, eph.SVH, 8, scaled(eph.TGD[0], p2m31), 10, eph.IODC, 1, flag(eph.Fit > 2))
	case 1045, 1046:
		f0, f1, f2 := f(p2m34, p2m46, p2m59)
		w.Put(6, prn, 12, eph.Week-1024, 10, eph.IODE, 8, eph.SVA, 14, idot, 14, scaled(toc, 60), 6, f2, 21, f1, 31, f0)
		orbit(w, eph, 16, p2m29, p2m5, 14, 60)
		w.Put(10, scaled(eph.TGD[0], p2m32)) // E5a と E1
		if msg == 1045 {
			w.Put(2, eph.SVH>>4, 1, eph.SVH>>3, 7, 0)
		} else {
			w.Put(10, scaled(eph.TGD[1], p2m32), 2, eph.SVH>>7, 1, eph.SVH>>6, 2, eph.SVH>>1, 1, eph.SVH) // E5b と E1
		}
	case 1042, 63:
		_, toc = gtime.GPSToBDT(eph.Toc).BeiDou()
		f0, f1, f2 := f(p2m33, p2m50, p2m66)
		w.Put(6, prn, 13, eph.Week, 4, eph.SVA, 14, idot, 5, eph.IODE, 17, scaled(toc, 8), 11, f2, 22, f1, 24, f0, 5, eph.IODC)
		orbit(w, eph, 18, p2m31, p2m6, 17, 8)
		w.Put(10, scaled(eph.TGD[0], 1e-10), 10, scaled(eph.TGD[1], 1e-10), 1, eph.SVH)
	case 1041:
		f0, f1, f2 := f(p2m31, p2m43, p2m55)
		w.Put(6, prn, 10, eph.Week, 22, f0, 16, f1, 8, f2, 4, eph.SVA, 16, scaled(toc, 16), 8, scaled(eph.TGD[0], p2m31))
		w.Put(22, angle(eph.DeltaN, p2m41), 8, eph.IODE, 10, 0, 2, eph.SVH)
		w.Put(15, scaled(eph.Cuc, p2m28), 15, scaled(eph.Cus, p2m28), 15, scaled(eph.Cic, p2m28), 15, scaled(eph.Cis, p2m28))
		w.Put(15, scaled(eph.Crc, 0.0625), 15, scaled(eph.Crs, 0.0625), 14, idot, 32, angle(eph.M0, p2m31), 16, scaled(eph.Toes, 16))
		w.Put(32, scaled(eph.E, p2m33), 32, scaled(math.Sqrt(eph.A), p2m19), 32, angle(eph.OMG0, p2m31), 32, angle(eph.Omega, p2m31))
		w.Put(22, angle(eph.OMGDot, p2m41), 32, angle(eph.I0, p2m31), 4, 0)
	}
	return appendMessage(b, w)
}

// AppendGLOEphemeris は、GLONASS の暦 g から 1020 を作って b に加える。
func (e *Encoder) AppendGLOEphemeris(b []byte, g *navstore.GLOEphemeris) []byte {
	if g.Sat.System() != gnss.GLONASS {
		return b
	}
	tof, toe := gtime.GPSToUTC(g.Tof).Add(moscow), gtime.GPSToUTC(g.Toe).Add(moscow)
	frame, c := tof.Calendar(), toe.Calendar()
	days := int(math.Floor(tof.Sub(gtime.Date(frame.Year/4*4, 1, 1, 0, 0, 0))/86400 + 1)) // うるう年の初めからの日数
	tb := scaled(float64(c.Hour*3600+c.Min*60)+c.Sec, 900)
	w := new(bits.Writer)
	w.Put(12, 1020, 6, g.Sat.PRN(), 5, g.FCN+7, 1, g.SVH>>1, 1, g.SVH>>2, 2, g.Flags>>2)
	w.Put(5, frame.Hour, 6, frame.Min, 1, scaled(frame.Sec, 30), 1, g.SVH, 1, g.Flags>>4, 7, tb)
	for i := range 3 {
		w.PutSignMag(24, round(g.Vel[i]/p2m20/1e3)).PutSignMag(27, round(g.Pos[i]/p2m11/1e3)).PutSignMag(5, round(g.Acc[i]/p2m30/1e3))
	}
	w.Put(1, g.Flags>>5).PutSignMag(11, scaled(g.GammaN, p2m40))
	// RTKLIB は、ln に SVH の別のビット(Cn の有無)を書くため、正常な衛星が異常と伝わる。
	w.Put(2, g.Flags, 1, g.SVH>>3).PutSignMag(22, scaled(g.TauN, p2m30)).PutSignMag(5, scaled(g.DTauN, p2m30))
	w.Put(5, g.Age, 1, g.Flags>>6, 4, g.SVA, 11, days, 2, g.Flags>>7)
	w.Put(1, 0, 11, 0, 32, 0, 5, 0, 22, 0, 1, 0, 7, 0) // 追加の情報なし
	return appendMessage(b, w)
}
