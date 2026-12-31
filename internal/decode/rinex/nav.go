package rinex

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// navigation は航法ファイルの本文を読む。
func (d *decoder) navigation() {
	var (
		data [48]float64
		n    int
		sat  gnss.Sat
		toc  gtime.Time
		v4   recordType
	)
	// values は、行の at 文字目から19文字ずつ、count 個の値を data に加える。
	values := func(b []byte, at, count int) {
		for k := range count {
			if n < len(data) {
				data[n] = column.Float(b, at+19*k, 19)
				n++
			}
		}
	}
	for {
		b, ok := d.sc.next()
		if !ok {
			return
		}
		if d.ver >= 400 {
			if len(b) > 0 && b[0] == '>' {
				v4, n = parseRecordType(b), 0
				continue
			}
			switch v4.class {
			case "":
				continue
			case "STO":
				d.systemTime(b, &v4)
				continue
			case "ION":
				if n == 0 {
					values(b, 23, 3)
				} else {
					values(b, 4, 4)
				}
				if setIono(&d.out.Nav.Params.Iono, v4.sys, data[:n]) {
					n = 0
				}
				continue
			}
		}
		at := 4 // 版3以降と、版2の Galileo、QZSS は、行頭が "G01" の形
		if d.ver < 300 && d.sys != gnss.Galileo && d.sys != gnss.QZSS {
			at = 3
		}
		if n == 0 {
			sat = d.navSat(b)
			if toc, ok = column.Epoch(b, at, 19); !ok {
				continue
			}
			values(b, at+19, 3)
			continue
		}
		values(b, at, 4)
		if d.finish(sat, toc, data[:n]) {
			n = 0
		}
	}
}

// navSat は、暦の1行目から衛星を読む。版3以降では、続く行の数を決める系も更新する。
func (d *decoder) navSat(b []byte) gnss.Sat {
	if d.ver >= 300 || d.sys == gnss.Galileo || d.sys == gnss.QZSS {
		sat, _ := gnss.ParseSat(string(column.Bytes(b, 0, 3)))
		if d.ver >= 300 {
			if d.sys = sat.System(); d.sys == gnss.NoSystem {
				d.sys = gnss.GPS
				if len(b) > 0 && b[0] == 'S' {
					d.sys = gnss.SBAS
				} else if len(b) > 0 && b[0] == 'R' {
					d.sys = gnss.GLONASS
				}
			}
		}
		return sat
	}
	prn := column.Int(b, 0, 2)
	switch {
	case d.sys == gnss.SBAS:
		return gnss.NewSat(gnss.SBAS, prn+100)
	case d.sys == gnss.GLONASS:
		return gnss.NewSat(gnss.GLONASS, prn)
	case prn >= 93 && prn <= 97:
		return gnss.NewSat(gnss.QZSS, prn+100)
	}
	return gnss.NewSat(gnss.GPS, prn)
}

// finish は、1つの暦の値がそろっていれば加え、true を返す。
func (d *decoder) finish(sat gnss.Sat, toc gtime.Time, v []float64) bool {
	need := 31
	switch {
	case d.sys == gnss.GLONASS && d.ver >= 305:
		need = 19
	case d.sys == gnss.GLONASS || d.sys == gnss.SBAS:
		need = 15
	}
	if len(v) < need {
		return false
	}
	if sat == 0 || !d.mask.Has(d.sys) {
		return true
	}
	nav := &d.out.Nav
	switch sat.System() {
	case gnss.GLONASS:
		nav.GLO = append(nav.GLO, gloEphemeris(d.ver, sat, toc, v))
	case gnss.SBAS:
		nav.SBAS = append(nav.SBAS, sbasEphemeris(sat, toc, v))
	default:
		nav.Eph = append(nav.Eph, ephemeris(sat, toc, v))
	}
	return true
}

func adjust(t, ref gtime.Time, period float64) gtime.Time {
	switch d := t.Sub(ref); {
	case d < -period/2:
		return t.Add(period)
	case d > period/2:
		return t.Add(-period)
	}
	return t
}

const (
	day  = 86400.0
	week = 604800.0
)

// ephemeris は、GPS と同じ並びの31個の値を暦に直す。
func ephemeris(sat gnss.Sat, toc gtime.Time, v []float64) navstore.Ephemeris {
	e := navstore.Ephemeris{
		Sat: sat, Toc: toc, F0: v[0], F1: v[1], F2: v[2],
		A: float64(v[10] * v[10]), E: v[8], I0: v[15], OMG0: v[13], Omega: v[17], M0: v[6],
		DeltaN: v[5], OMGDot: v[18], IDot: v[19],
		Crc: v[16], Crs: v[4], Cuc: v[7], Cus: v[9], Cic: v[12], Cis: v[14],
		IODE: column.ToInt(v[3]), Toes: v[11], Week: column.ToInt(v[21]), SVH: column.ToInt(v[24]),
	}
	e.TGD[0] = v[25]
	at := func(tow float64) gtime.Time { return adjust(gtime.FromGPS(e.Week, tow), toc, week) }
	e.Toe, e.Ttr = at(v[11]), at(v[27])
	e.SVA = navstore.URAIndex(v[23])
	switch sat.System() {
	case gnss.GPS, gnss.QZSS:
		e.IODC, e.Code, e.Flag = column.ToInt(v[26]), column.ToInt(v[20]), column.ToInt(v[22])
		e.Fit = v[28]
		if sat.System() == gnss.QZSS { // 0 は2時間、1 はそれより長い
			e.Fit = 2
			if v[28] == 0 {
				e.Fit = 1
			}
		}
	case gnss.Galileo:
		e.Code, e.SVA, e.TGD[1] = column.ToInt(v[20]), navstore.SISAIndex(v[23]), v[26]
		if e.Code&5 == 0 { // E1-B も E5b-I も含まない
			e.Type = 1
		}
	case gnss.BeiDou:
		e.IODC, e.TGD[1] = column.ToInt(v[28]), v[26]
		e.Toc = gtime.BDTToGPS(toc)
		at := func(tow float64) gtime.Time {
			return adjust(gtime.BDTToGPS(gtime.FromBeiDou(e.Week, tow)), toc, week)
		}
		e.Toe, e.Ttr = at(v[11]), at(v[27])
		if prn := sat.PRN(); prn < 6 || prn > 58 {
			e.Type = 1
		}
	}
	return e
}

func gloEphemeris(ver int, sat gnss.Sat, toc gtime.Time, v []float64) navstore.GLOEphemeris {
	w, tow := toc.GPS()
	toc = gtime.FromGPS(w, math.Floor((tow+450)/900)*900) // 15分単位に丸める(UTC)
	tod := v[2]                                           // 版2は日の始めから、版3以降は週の始めからの秒数
	if ver >= 300 {
		tod = math.Mod(tod, day)
	}
	tof := adjust(gtime.FromGPS(w, tod+float64(math.Floor(tow/day)*day)), toc, day)
	g := navstore.GLOEphemeris{
		Sat: sat, Toe: gtime.UTCToGPS(toc), Tof: gtime.UTCToGPS(tof),
		IODE: int(math.Mod(tow+10800, day)/900 + 0.5),
		TauN: -v[0], GammaN: v[1], SVH: column.ToInt(v[6]), FCN: column.ToInt(v[10]), Age: column.ToInt(v[14]),
	}
	motion(v, &g.Pos, &g.Vel, &g.Acc)
	if ver >= 305 {
		g.Flags, g.DTauN, g.SVA = column.ToInt(v[15]), v[16], column.ToInt(v[17])
		g.SVH |= column.ToInt(v[18]) << 1
	}
	if g.FCN > 128 { // 負の番号に 256 を足して書く受信機がある
		g.FCN -= 256
	}
	return g
}

func sbasEphemeris(sat gnss.Sat, toc gtime.Time, v []float64) navstore.SBASEphemeris {
	w, _ := toc.GPS()
	s := navstore.SBASEphemeris{
		Sat: sat, T0: toc, Tof: adjust(gtime.FromGPS(w, v[2]), toc, week),
		Af0: v[0], Af1: v[1], SVH: column.ToInt(v[6]), SVA: navstore.URAIndex(v[10]),
	}
	motion(v, &s.Pos, &s.Vel, &s.Acc)
	return s
}

// motion は、km 単位の位置、速度、加速度を m 単位に直す。
func motion(v []float64, pos, vel, acc *[3]float64) {
	for i := range 3 {
		pos[i], vel[i], acc[i] = v[3+4*i]*1e3, v[4+4*i]*1e3, v[5+4*i]*1e3
	}
}

// recordType は、版4の記録の先頭行。class が空なら、対応していない記録。
type recordType struct {
	class string // "EPH"、"STO"、"ION"
	sys   gnss.System
	key   string // STO の時刻系の組("GPUT" など)
	time  gtime.Time
}

// 対応する版4の記録。"x" は衛星番号。
var recordTypes = map[string]gnss.System{
	"EPH G LNAV": gnss.GPS, "EPH S SBAS": gnss.SBAS, "EPH R FDMA": gnss.GLONASS,
	"EPH E INAV": gnss.Galileo, "EPH E FNAV": gnss.Galileo, "EPH J LNAV": gnss.QZSS,
	"EPH C D1": gnss.BeiDou, "EPH C D2": gnss.BeiDou, "EPH I LNAV": gnss.NavIC,
	"STO G LNAV": gnss.GPS, "STO R FDMA": gnss.GLONASS, "STO E IFNV": gnss.Galileo,
	"STO J LNAV": gnss.QZSS, "STO C D1D2": gnss.BeiDou, "STO I LNAV": gnss.NavIC,
	"ION G LNAV": gnss.GPS, "ION E IFNV": gnss.Galileo, "ION J LNAV": gnss.QZSS,
	"ION C D1D2": gnss.BeiDou, "ION I LNAV": gnss.NavIC,
}

// parseRecordType は "> EPH G01 LNAV" のような行を読む。
func parseRecordType(b []byte) recordType {
	class, letter, msg := column.Text(b, 2, 3), column.Text(b, 6, 1), column.Text(b, 10, 4)
	if sys, ok := recordTypes[class+" "+letter+" "+msg]; ok {
		return recordType{class: class, sys: sys}
	}
	return recordType{}
}

// systemTime は、版4の時刻系の差の記録(2行)を1行ずつ読む。
func (d *decoder) systemTime(b []byte, r *recordType) {
	if r.key == "" {
		var ok bool
		if r.time, ok = column.Epoch(b, 4, 19); ok {
			r.key = string(column.Bytes(b, 24, 4))
		} else {
			r.class = ""
		}
		return
	}
	key := r.key
	r.class = ""
	tow, a0, a1, a2 := column.Float(b, 4, 19), column.Float(b, 23, 19), column.Float(b, 42, 19), column.Float(b, 61, 19)
	u := &d.out.Nav.Params.UTC
	switch key {
	case "GLUT":
		u.GLONASS[0] = a0
	case "GLGP":
		u.GLONASS[1] = a0
	case "GPUT", "GAUT", "QZUT", "BDUT", "IRUT":
		w, _ := r.time.GPS()
		if key == "BDUT" {
			w, _ = r.time.BeiDou()
		}
		v := utcOf(u, key)
		v[0], v[1], v[2], v[3] = a0, a1, tow, float64(w)
		if key == "IRUT" {
			v[8] = a2
		}
	}
}

// setIono は、版4の電離層の係数がそろっていれば写し、true を返す。
func setIono(p *navstore.Iono, sys gnss.System, v []float64) bool {
	if sys == gnss.Galileo && len(v) >= 4 {
		copy(p.Galileo[:], v)
		return true
	}
	if len(v) < 8 {
		return false
	}
	switch sys {
	case gnss.GPS:
		copy(p.GPS[:], v)
	case gnss.QZSS:
		copy(p.QZSS[:], v)
	case gnss.BeiDou:
		copy(p.BeiDou[:], v)
	case gnss.NavIC:
		copy(p.NavIC[:], v)
	}
	return true
}

// clocks は時計ファイルの本文から、衛星時計(AS)を読む。
func (d *decoder) clocks() {
	epochAt, valueAt := 8, 40
	if d.ver >= 304 {
		epochAt, valueAt = 13, 45
	}
	for {
		b, ok := d.sc.next()
		if !ok {
			return
		}
		if len(b) < epochAt || b[0] != 'A' || b[1] != 'S' {
			continue
		}
		t, ok := column.Epoch(b, epochAt, 26)
		sat, err := gnss.ParseSat(string(column.Bytes(b, 3, 4)))
		if !ok || err != nil || !d.mask.Has(sat.System()) {
			continue
		}
		c := &d.out.Clocks
		if n := len(*c); n == 0 || math.Abs(t.Sub((*c)[n-1].Time)) > 1e-9 {
			*c = append(*c, Clock{Time: t})
		}
		last := &(*c)[len(*c)-1]
		last.Bias[sat], last.Sigma[sat] = column.Float(b, valueAt, 19), float32(column.Float(b, valueAt+20, 19))
	}
}
