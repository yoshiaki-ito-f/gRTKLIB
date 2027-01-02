package solution

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

const knot = 0.514444444 // m/s

// checksum は、start の $ の次から末尾までの検査値と改行を書く。
func (l *line) checksum(start int) {
	const hex = "0123456789ABCDEF"
	var sum byte
	for _, c := range l.b[start+1:] {
		sum ^= c
	}
	l.b = append(l.b, '*', hex[sum>>4], hex[sum&15], '\r', '\n')
}

// nmeaTime は UTC の暦を返す。秒が小数2桁で 60.00 と書かれないように繰り上げる。
func nmeaTime(t gtime.Time) gtime.Calendar {
	t = gtime.GPSToUTC(t)
	if t.Frac >= 0.995 {
		t.Sec++
		t.Frac = 0
	}
	return t.Calendar()
}

// latLon は「度分.分、半球」を緯度、経度の順に書く。
func (l *line) latLon(g coord.Geodetic) {
	one := func(rad float64, width int, plus, minus string) {
		d := coord.ToDMS(coord.ToDeg(math.Abs(rad)), 7)
		l.str(",").z(d.Deg, width, 0).z(d.Min+d.Sec/60, 10, 7)
		if rad >= 0 {
			l.str(plus)
		} else {
			l.str(minus)
		}
	}
	one(g.Lat, 2, ",N", ",S")
	one(g.Lon, 3, ",E", ",W")
}

func (l *line) hms(c gtime.Calendar) *line {
	return l.zd(c.Hour, 2).zd(c.Min, 2).z(c.Sec, 5, 2)
}

func (w *Writer) appendRMC(b []byte, s *Solution) []byte {
	l, start := line{b: b}, len(b)
	if s.Status == None {
		l.str("$GNRMC,,,,,,,,,,,,,").checksum(start)
		return l.b
	}
	c := nmeaTime(s.Time)
	g := s.Pos.Geodetic()
	v := g.ToENU(s.Vel)
	speed := v.Norm()
	if speed >= 1 { // 遅いときは方位が定まらないので、前の値を使う
		w.dir = coord.ToDeg(math.Atan2(v[0], v[1]))
		if w.dir < 0 {
			w.dir += 360
		}
	}
	mode := "A"
	switch s.Status {
	case DGPS, SBAS:
		mode = "D"
	case Float, Fix:
		mode = "R"
	case PPP:
		mode = "P"
	}
	l.str("$GNRMC,").hms(c).str(",A")
	l.latLon(g)
	l.str(",").f(speed/knot, 4, 2).str(",").f(w.dir, 4, 2).str(",")
	l.zd(c.Day, 2).zd(c.Month, 2).zd(c.Year%100, 2).str(",0.0,E,").str(mode).str(",V")
	l.checksum(start)
	return l.b
}

// AppendGGA は、GGA だけを書く。NTRIP の基準局に、ローバーの位置を知らせるために使う。
func (w *Writer) AppendGGA(b []byte, s *Solution) []byte { return w.appendGGA(b, s) }

func (w *Writer) appendGGA(b []byte, s *Solution) []byte {
	l, start := line{b: b}, len(b)
	if s.Status == None {
		l.str("$GNGGA,,,,,,,,,,,,,,").checksum(start)
		return l.b
	}
	quality := map[Status]int{Single: 1, DGPS: 2, PPP: 3, Fix: 4, Float: 5, DeadReckoning: 6}[s.Status]
	g := s.Pos.Geodetic()
	h := w.geoidHeight(g)
	l.str("$GNGGA,").hms(nmeaTime(s.Time))
	l.latLon(g)
	l.str(",").d(quality, 1).str(",").zd(s.NumSat, 2).str(",1.0,")
	l.f(g.H-h, 0, 3).str(",M,").f(h, 0, 3).str(",M,").f(float64(s.Age), 0, 1).str(",0000")
	l.checksum(start)
	return l.b
}

// nmeaGroups は、GSA と GSV で1つにまとめる系。番号は NMEA の系の番号。
var nmeaGroups = [...]struct {
	sys    gnss.System
	talker string
	id     int
}{
	{gnss.GPS | gnss.SBAS, "GP", 1}, {gnss.GLONASS, "GL", 2}, {gnss.Galileo, "GA", 3},
	{gnss.BeiDou, "GB", 4}, {gnss.QZSS, "GQ", 5}, {gnss.NavIC, "GI", 6},
}

// nmeaPRN は NMEA での衛星番号を返す。
func nmeaPRN(s gnss.Sat) int {
	switch p := s.PRN(); s.System() {
	case gnss.SBAS:
		return p - 87
	case gnss.GLONASS:
		return p + 64
	case gnss.QZSS:
		return p - 192
	default:
		return p
	}
}

func appendGSA(b []byte, s *Solution, sats []SatStatus) []byte {
	l := line{b: b}
	var all gnss.System
	nsys := 0
	var azel []coord.AzEl
	for i := range sats {
		if sats[i].Used {
			if sys := sats[i].Sat.System(); !all.Has(sys) {
				all |= sys
				nsys++
			}
			azel = append(azel, sats[i].AzEl)
		}
	}
	dop := coord.ComputeDOP(azel, 0)
	for _, g := range nmeaGroups {
		if !all.Has(g.sys) {
			continue
		}
		start := len(l.b)
		talker := g.talker
		if nsys > 1 {
			talker = "GN"
		}
		l.str("$").str(talker)
		if s.Status != None {
			l.str("GSA,A,3")
		} else {
			l.str("GSA,A,1")
		}
		n := 0
		for i := range sats {
			if n < 12 && sats[i].Used && g.sys.Has(sats[i].Sat.System()) {
				l.str(",").zd(nmeaPRN(sats[i].Sat), 2)
				n++
			}
		}
		for ; n < 12; n++ {
			l.str(",")
		}
		l.str(",").f(dop.P, 3, 1).str(",").f(dop.H, 3, 1).str(",").f(dop.V, 3, 1).str(",").d(g.id, 1)
		l.checksum(start)
	}
	return l.b
}

func appendGSV(b []byte, sats []SatStatus) []byte {
	l := line{b: b}
	var view []*SatStatus
	for _, g := range nmeaGroups {
		view = view[:0]
		for i := range sats {
			if len(view) < 36 && sats[i].AzEl.El > 0 && g.sys.Has(sats[i].Sat.System()) {
				view = append(view, &sats[i])
			}
		}
		msgs := (len(view) + 3) / 4
		for m := range msgs {
			start := len(l.b)
			l.str("$").str(g.talker).str("GSV,").d(msgs, 1).str(",").d(m+1, 1).str(",").zd(len(view), 2)
			for k := 4 * m; k < 4*m+4; k++ {
				if k >= len(view) {
					l.str(",,,,")
					continue
				}
				s := view[k]
				az := coord.ToDeg(s.AzEl.Az)
				if az < 0 {
					az += 360
				}
				snr := 0.0
				if len(s.Signals) > 0 {
					snr = float64(s.Signals[0].SNR) * 0.001
				}
				l.str(",").zd(nmeaPRN(s.Sat), 2).str(",").z(coord.ToDeg(s.AzEl.El), 2, 0)
				l.str(",").z(az, 3, 0).str(",").z(snr, 2, 0)
			}
			l.str(",0").checksum(start)
		}
	}
	return l.b
}
