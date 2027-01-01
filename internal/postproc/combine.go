package postproc

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// combine は、前向きの解 fwd と後ろ向きの解 bwd を、時刻ごとに1つの解にまとめる。どちらも時刻順に
// 並べる。種類が違えば良いほうを採り、同じなら、共分散で重みを付けて平均する。
func combine(c *config.Config, fwd, bwd []located, emit func(*located) error) error {
	for i, j := 0, 0; i < len(fwd) || j < len(bwd); {
		var s located
		switch {
		case j >= len(bwd):
			s = fwd[i]
			i++
		case i >= len(fwd):
			s = bwd[j]
			j++
		default:
			f, b := &fwd[i], &bwd[j]
			dt := f.Time.Sub(b.Time)
			if dt < -gtime.Tolerance {
				s = *f
				i++
				break
			} else if dt > gtime.Tolerance {
				s = *b
				j++
				break
			}
			i++
			j++
			if f.Status < b.Status {
				s = *f
			} else if f.Status > b.Status {
				s = *b
			} else {
				var ok bool
				if s, ok = smooth(c, f, b); !ok {
					continue
				}
				s.Time = f.Time.Add(-dt / 2)
			}
		}
		if err := emit(&s); err != nil {
			return err
		}
	}
	return nil
}

// smooth は、種類の同じ2つの解を、共分散で重みを付けて平均する。
func smooth(c *config.Config, f, b *located) (s located, ok bool) {
	s = *f
	xf, xb := f.Pos, b.Pos
	if c.Mode == config.MovingBase { // 両者で基準局の位置が違うので、基線を平均する
		xf, xb = f.Pos.Sub(f.base), b.Pos.Sub(b.base)
	}
	moving := c.Mode == config.Kinematic || c.Mode == config.MovingBase
	if moving && s.Status == solution.Fix && !agree(xf, f.PosCov, xb, b.PosCov) {
		s.Status = solution.Float
	}
	if s.Pos, s.PosCov, ok = average(xf, f.PosCov, xb, b.PosCov); !ok {
		return s, false
	}
	if c.Mode == config.MovingBase {
		for i := range s.Pos {
			s.Pos[i] += s.base[i]
		}
	}
	if c.Dynamics != config.NoDynamics {
		s.Vel, s.VelCov, ok = average(f.Vel, f.VelCov, b.Vel, b.VelCov)
	}
	return s, ok
}

func average(xf coord.ECEF, cf solution.Cov, xb coord.ECEF, cb solution.Cov) (x coord.ECEF, c solution.Cov, ok bool) {
	qf, qb := cf.Matrix(), cb.Matrix()
	var q coord.Mat3
	err := mat.Smooth(xf[:], qf[:], xb[:], qb[:], 3, x[:], q[:])
	return x, solution.NewCov(q), err == nil
}

// agree は、2つの値の差が、標準偏差の4倍以内に収まっているかどうかを返す。
func agree(xf coord.ECEF, cf solution.Cov, xb coord.ECEF, cb solution.Cov) bool {
	for i := range xf {
		d := xf[i] - xb[i]
		if d*d > 16*float64(cf[i]+cb[i]) {
			return false
		}
	}
	return true
}
