package solution

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Writer は解を文字列にする。NMEA が直前の進行方位を使うため、出力先ごとに1つ作る。
// 並行に使ってはならない。各メソッドは b の後ろに書き足して返す。
type Writer struct {
	opt   config.Output
	geoid coord.Geoid
	dir   float64 // 最後に求めた進行方位(度)
}

// NewWriter は出力の設定 opt に従う Writer を作る。geoid が nil なら内蔵モデルを使う。
func NewWriter(opt config.Output, geoid coord.Geoid) *Writer {
	if geoid == nil {
		geoid = coord.EmbeddedGeoid
	}
	return &Writer{opt: opt, geoid: geoid}
}

// geoidHeight はジオイド高を返す。モデルの範囲外では 0。
func (w *Writer) geoidHeight(g coord.Geodetic) float64 {
	h, ok := w.geoid.Height(g)
	if !ok {
		return 0
	}
	return h
}

func (w *Writer) digits() int { return min(max(w.opt.TimeDigits, 0), 20) }

// AppendSolution は解1件を書く。base は基準局の位置で、FormatENU だけで使う。
// 設定した条件に合わない解は書かない。
func (w *Writer) AppendSolution(b []byte, s *Solution, base coord.ECEF) []byte {
	o := &w.opt
	if s.Status == None || w.suppressed(s, o.NMEAInterval[0]) {
		return b
	}
	switch o.Format {
	case config.FormatNMEA:
		return w.appendGGA(w.appendRMC(b, s), s)
	case config.FormatENU:
		if base.Norm() <= 0 {
			return b
		}
	case config.FormatLLH, config.FormatXYZ:
	default:
		return b
	}
	l := line{b, o.Separator()}
	w.time(&l, s.Time)
	switch o.Format {
	case config.FormatLLH:
		w.llh(&l, s)
	case config.FormatXYZ:
		w.xyz(&l, s)
	case config.FormatENU:
		w.enu(&l, s, base)
	}
	return l.str("\r\n").b
}

// AppendSatellites は衛星の情報を書く。NMEA 以外では何も書かない。
// sats は衛星番号の順。
func (w *Writer) AppendSatellites(b []byte, s *Solution, sats []SatStatus) []byte {
	if w.opt.Format != config.FormatNMEA || w.suppressed(s, w.opt.NMEAInterval[1]) {
		return b
	}
	return appendGSV(appendGSA(b, s, sats), sats)
}

// suppressed は、誤差が大きいか、NMEA の出力間隔に合わないために書かない解かを返す。
func (w *Writer) suppressed(s *Solution, interval float64) bool {
	if w.opt.MaxStd > 0 && s.PosCov.maxStd() > w.opt.MaxStd {
		return true
	}
	return w.opt.Format == config.FormatNMEA &&
		(interval < 0 || !gtime.InSpan(s.Time, gtime.Time{}, gtime.Time{}, interval))
}

func (w *Writer) time(l *line, t gtime.Time) {
	n := w.digits()
	if w.opt.TimeSys != config.GPST {
		t = gtime.GPSToUTC(t)
	}
	if w.opt.TimeSys == config.JST {
		t = t.Add(9 * 3600)
	}
	if w.opt.Calendar {
		l.b = t.Append(l.b, n)
		return
	}
	week, tow := t.GPS()
	if 86400*7-tow < 0.5/math.Pow(10, float64(n)) {
		week++
		tow = 0
	}
	width := 6
	if n > 0 {
		width += n + 1
	}
	l.d(week, 4).str(l.sep[:min(len(l.sep), 16)]).f(tow, width, n)
}

func (w *Writer) xyz(l *line, s *Solution) {
	l.sf(s.Pos[0], 14, 4).sf(s.Pos[1], 14, 4).sf(s.Pos[2], 14, 4)
	l.quality(s, s.PosCov.Matrix(), [6]int{0, 4, 8, 1, 5, 2})
	if w.opt.Velocity {
		l.velocity(s.Vel, s.VelCov.Matrix(), [3]int{0, 1, 2}, [6]int{0, 4, 8, 1, 5, 2})
	}
}

// nedOrder は、ENU の共分散から n、e、u、ne、eu、un を取り出す位置。
var nedOrder = [6]int{4, 0, 8, 1, 2, 5}

func (w *Writer) llh(l *line, s *Solution) {
	g := s.Pos.Geodetic()
	q := g.CovToENU(s.PosCov.Matrix())
	h := g.H
	if w.opt.Geodetic {
		h -= w.geoidHeight(g)
	}
	lat, lon := coord.ToDeg(g.Lat), coord.ToDeg(g.Lon)
	if w.opt.DMS {
		for _, v := range [2]float64{lat, lon} {
			d := coord.ToDMS(v, 5)
			l.sf(d.Deg, 4, 0).str(l.sep).z(d.Min, 2, 0).str(l.sep).z(d.Sec, 8, 5)
		}
	} else {
		l.sf(lat, 14, 9).sf(lon, 14, 9)
	}
	l.sf(h, 10, 4)
	l.quality(s, q, nedOrder)
	if w.opt.Velocity {
		l.velocity(g.ToENU(s.Vel), g.CovToENU(s.VelCov.Matrix()), [3]int{1, 0, 2}, nedOrder)
	}
}

func (w *Writer) enu(l *line, s *Solution, base coord.ECEF) {
	g := base.Geodetic()
	e := g.ToENU(s.Pos.Sub(base))
	l.sf(e[0], 14, 4).sf(e[1], 14, 4).sf(e[2], 14, 4)
	l.quality(s, g.CovToENU(s.PosCov.Matrix()), [6]int{0, 4, 8, 1, 5, 2})
}

// quality は、解の種類、衛星数、標準偏差、補正の古さ、比を書く。
// order は共分散 q のうち、書く順の要素の位置。
func (l *line) quality(s *Solution, q coord.Mat3, order [6]int) {
	l.sd(int(s.Status), 3).sd(s.NumSat, 3)
	for i, k := range order {
		if i < 3 {
			l.sf(sqrt0(q[k]), 8, 4)
		} else {
			l.sf(sqvar(q[k]), 8, 4)
		}
	}
	l.sf(float64(s.Age), 6, 2).sf(float64(s.Ratio), 6, 1)
}

func (l *line) velocity(v [3]float64, q coord.Mat3, axis [3]int, order [6]int) {
	for _, i := range axis {
		l.sf(v[i], 10, 5)
	}
	l.sf(sqrt0(q[order[0]]), 9, 5).sf(sqrt0(q[order[1]]), 8, 5).sf(sqrt0(q[order[2]]), 8, 5)
	for _, k := range order[3:] {
		l.sf(sqvar(q[k]), 8, 5)
	}
}
