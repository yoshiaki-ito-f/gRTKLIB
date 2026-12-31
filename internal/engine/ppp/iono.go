package ppp

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const (
	maxAgeIono  = 300.0    // 広域電離層補正を使ってよい時間(s)
	maxAreaDist = 1e5      // 区域の基準点までの距離の上限(km)
	tecuDelay   = 40.31e16 // 1 TECU の遅延に、周波数の2乗を掛けたもの
)

// ionoConstraint は、MADOCA-PPP の広域電離層補正で、収束の途中の電離層の状態を拘束する。
type ionoConstraint struct {
	horizontal, vertical float64 // 位置の標準偏差がこれを下回れば、拘束しない(m)
	maxStd, ratio        float64 // 使う補正の標準偏差の上限(m)と、分散に掛ける係数

	last solution.Cov // 前回の解の位置の共分散
	sat  [gnss.MaxSat + 1]struct {
		time       gtime.Time // 補正が無ければゼロ値
		delay, std float64    // 視線方向の L1 の遅延(m)
	}
}

func newIonoConstraint(cfg *config.Config) ionoConstraint {
	return ionoConstraint{
		horizontal: option(cfg.PPPOpt, "-IONOCORR_THRE_H=", 2),
		vertical:   option(cfg.PPPOpt, "-IONOCORR_THRE_V=", 3),
		maxStd:     option(cfg.PPPOpt, "-IONOCORR_REJ_STD=", 1),
		ratio:      option(cfg.PPPOpt, "-IONOCORR_COV_RATIO=", 1),
	}
}

// update は、位置 r に最も近い区域の補正を取り込む。該当する区域が無ければ、前の値を残す。
func (c *ionoConstraint) update(r coord.ECEF, nav navstore.View) {
	if r == (coord.ECEF{}) {
		return
	}
	pos := r.Geodetic()
	lat, lon := coord.ToDeg(pos.Lat), coord.ToDeg(pos.Lon)
	var best *navstore.Area
	nearest := maxAreaDist
	for _, re := range nav.Regions() {
		if re == nil || re.Alert {
			continue
		}
		for _, a := range re.Areas {
			if a == nil || !a.Valid {
				continue
			}
			ref := coord.Geodetic{Lat: a.Ref[0] * coord.Deg, Lon: a.Ref[1] * coord.Deg}
			d := r.Sub(ref.ECEF()).Norm() / 1e3
			inside := math.Abs(lat-a.Ref[0]) <= a.Span[0] && math.Abs(lon-a.Ref[1]) <= a.Span[1]
			if a.Circle {
				inside = d <= a.Span[0]
			}
			if d <= nearest && inside {
				best, nearest = a, d
			}
		}
	}
	if best == nil {
		return
	}
	clear(c.sat[:])
	dlat, dlon := lat-best.Ref[0], lon-best.Ref[1]
	for i := range best.Sats {
		t := &best.Sats[i]
		fcn, _ := nav.GLOChannel(t.Sat)
		f := gnss.Frequency(t.Sat.System(), code1C, fcn)
		if f == 0 {
			continue
		}
		tec := t.Coef[0]
		if best.Type >= 1 {
			tec += float64(t.Coef[1]*dlat) + float64(t.Coef[2]*dlon)
		}
		if best.Type >= 2 {
			tec += t.Coef[3] * dlat * dlon
		}
		if best.Type >= 3 {
			tec += float64(t.Coef[4]*square(dlat)) + float64(t.Coef[5]*square(dlon))
		}
		o := &c.sat[t.Sat]
		o.time, o.delay, o.std = t.Time, tecuDelay/(f*f)*tec, stecStd(t.SQI)
	}
}

// stecStd は、品質の番号を標準偏差(m)に直す。
func stecStd(sqi int) float64 {
	if sqi <= 0 || sqi >= 63 {
		return 5.4665
	}
	return (math.Pow(3, float64(sqi>>3&7))*(1+float64(sqi&7)/4) - 1) * 1e-3
}

// converged は、前回の位置が収束しているかどうかを返す。
func (c *ionoConstraint) converged(r coord.ECEF) bool {
	if math.Abs(c.horizontal) <= 0x1p-1022 {
		return true
	}
	q := c.last.Matrix()
	if c.vertical <= 0 {
		d := math.Sqrt(max(q[0]+q[4]+q[8], 0))
		return d != 0 && d < c.horizontal
	}
	e := r.Geodetic().CovToENU(q)
	h, v := math.Sqrt(max(e[0]+e[4], 0)), math.Sqrt(max(e[8], 0))
	return h != 0 && v != 0 && h < c.horizontal && v < c.vertical
}

// constrain は、電離層の状態を補正に近づける観測を加える。補正の、系ごとの共通の偏りは除く。
func (c *ionoConstraint) constrain(s *Solver, x *kf.State, pos coord.Geodetic, r coord.ECEF) {
	if c.converged(r) {
		return
	}
	each := func(f func(o *observation, clk int, v, slant float64)) {
		for i := range s.obs {
			o := &s.obs[i]
			switch o.system {
			case gnss.GPS, gnss.GLONASS, gnss.Galileo, gnss.QZSS:
			default:
				continue
			}
			p := &c.sat[o.Sat]
			if o.excluded || p.time.IsZero() || math.Abs(s.obs[0].Time.Sub(p.time)) > maxAgeIono || p.std > c.maxStd {
				continue
			}
			slant := model.IonosphereMapping(pos, o.azel)
			f(o, o.system.ClockIndex(), p.delay-float64(slant*x.X(keyIonosphere(o.Sat))), slant)
		}
	}
	var mean [gnss.NumClocks]float64
	var n [gnss.NumClocks]int
	each(func(_ *observation, clk int, v, _ float64) { mean[clk] += v; n[clk]++ })
	for i := range mean {
		if n[i] > 0 {
			mean[i] /= float64(n[i])
		}
	}
	each(func(o *observation, clk int, v, slant float64) {
		s.kobs.Add(v-mean[clk], square(c.sat[o.Sat].std)*c.ratio, kf.Coef{Key: keyIonosphere(o.Sat), H: slant})
	})
}
