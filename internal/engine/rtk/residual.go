package rtk

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const (
	glonassFact = 1.5 // GPS に対する観測誤差の比
	sbasFact    = 3.0
	freeFact    = 3.0 // 電離層フリー結合による分散の拡大

	maxNonlinear = 0.1 // 基線の長さで拘束するときの、基線に対する位置の誤差の比の上限
)

// undifference は、局 site の位置を r として、観測と幾何学的距離の差を求める。使わない観測は 0 にする。
func (s *Solver) undifference(site int, r coord.ECEF, obs []observation) {
	for i := range r {
		r[i] += s.disp[site][i]
	}
	pos := r.Geodetic()
	zenith := model.Saastamoinen(pos, coord.AzEl{El: math.Pi / 2}, 0)
	st := &s.sites[site]
	for i := range obs {
		o := &obs[i]
		o.res = [2 * maxFreq]float64{}
		dist, los, ok := coord.Range(o.orbit.Pos, r)
		if o.los = los; !ok {
			o.azel = coord.AzEl{}
			continue
		}
		o.azel = pos.AzEl(los)
		if o.azel.El < s.cfg.ElMask || site == rover && s.tab.Mask.Masked(r, o.azel) ||
			s.sel.Excluded(o.Sat, o.orbit.Var, o.orbit.Health) || s.tab.Exclusions.Excluded(o.Time, o.Sat) {
			continue
		}
		dry, _ := s.mapping(o.Time, pos, o.azel)
		dist += float64(dry*zenith) - float64(coord.C*o.orbit.Clock)
		s.residual(o, site, dist, st.Receiver.ReceiverDelay(st.Delta, o.azel, s.cfg.RcvPCV))
	}
}

// residual は、1機の衛星の、距離 dist との差を求める。
func (s *Solver) residual(o *observation, site int, dist float64, ant [model.NumAntennaFreq]float64) {
	weak := func(f int) bool {
		return s.cfg.SNRMaskOn[site] && f < len(s.cfg.SNRMask) && s.cfg.SNRMask[f].Masked(o.azel.El, o.Signal[f].SNRdB())
	}
	delay := func(f int) float64 {
		if k := o.antIndex[f]; k >= 0 {
			return ant[k]
		}
		return 0
	}
	if s.cfg.Iono == config.IonoFree {
		if o.freq[0] == 0 || o.freq[1] == 0 || weak(0) || weak(1) {
			return
		}
		c1, c2 := ionoFree(o.freq[0], o.freq[1])
		dist += float64(c1*delay(0)) + float64(c2*delay(1))
		a, b := &o.Signal[0], &o.Signal[1]
		if a.Phase != 0 && b.Phase != 0 {
			o.res[0] = float64(c1*a.Phase*coord.C/o.freq[0]) + float64(c2*b.Phase*coord.C/o.freq[1]) - dist
		}
		if a.Range != 0 && b.Range != 0 {
			o.res[1] = float64(c1*a.Range) + float64(c2*b.Range) - dist
		}
		return
	}
	for f := range s.nsig {
		g := &o.Signal[f]
		if o.freq[f] == 0 || weak(f) {
			continue
		}
		if g.Phase != 0 {
			o.res[f] = float64(g.Phase*coord.C)/o.freq[f] - dist - delay(f)
		}
		if g.Range != 0 {
			o.res[f+s.nsig] = g.Range - dist - delay(f)
		}
	}
}

// interpolate は、基準局の残差を、前のエポックとの間で移動局の時刻に補間する。
func (s *Solver) interpolate(ref []gnss.Observation, nav navstore.View) {
	now, t := ref[0].Time, s.obs[rover][0].Time
	if h := s.held[0]; len(h) == 0 || h[0].Time != now {
		s.held[0], s.held[1] = s.load(s.held[1], ref), s.held[0]
	}
	d, last := t.Sub(now), s.held[1]
	if math.Abs(d) < gtime.Tolerance || len(last) == 0 {
		return
	}
	dl := t.Sub(last[0].Time)
	if math.Abs(dl) > s.cfg.MaxAge*2 || dl == d {
		return
	}
	s.list = s.list[:0]
	for i := range last {
		s.list = append(s.list, last[i].Observation)
	}
	s.orbit(t, nav, last, s.list)
	s.undifference(base, s.ref, last)
	bySat := map[gnss.Sat]*observation{}
	for i := range last {
		bySat[last[i].Sat] = &last[i]
	}
	for i := range s.obs[base] {
		o := &s.obs[base][i]
		l := bySat[o.Sat]
		if l == nil {
			continue
		}
		for k := range o.res {
			if o.res[k] == 0 || l.res[k] == 0 {
				o.res[k] = 0
			} else {
				o.res[k] = (float64(dl*o.res[k]) - float64(d*l.res[k])) / (dl - d)
			}
		}
	}
	s.age = d
	if math.Abs(dl) > math.Abs(d) {
		s.age = dl
	}
}

// differences は、二重差の観測と、その誤差の共分散。
type differences struct {
	obs    kf.Obs
	ri, rj []float64 // 基準衛星と相手の衛星の、両局の差の分散
	block  []int     // 基準衛星を共有する観測のまとまりの大きさ
	cov    []float64
}

func (d *differences) reset() {
	d.obs.Reset()
	d.ri, d.rj, d.block = d.ri[:0], d.rj[:0], d.block[:0]
}

// add は観測を加える。h の番号に重複があってはならない。
func (d *differences) add(v, ri, rj float64, h []kf.Coef) {
	d.obs.Add(v, ri+rj, h...)
	d.ri, d.rj = append(d.ri, ri), append(d.rj, rj)
	d.block[len(d.block)-1]++
}

// covariance は、共分散行列を返す。同じ基準衛星による観測は相関を持つ。
func (d *differences) covariance() []float64 {
	n := d.obs.Len()
	if cap(d.cov) < n*n {
		d.cov = make([]float64, n*n)
	}
	d.cov = d.cov[:n*n]
	clear(d.cov)
	k := 0
	for _, m := range d.block {
		for i := k; i < k+m; i++ {
			for j := k; j < k+m; j++ {
				d.cov[i+j*n] = d.ri[i]
			}
			d.cov[i+i*n] += d.rj[i]
		}
		k += m
	}
	return d.cov
}

// slant は、1機の衛星の、状態から見た大気による遅延。
type slant struct {
	iono float64 // 電離層の写像の、両局の平均
	trop float64 // 湿潤遅延の、両局の差(m)
	dx   [2][3]float64
}

// difference は、状態 x での二重差の残差と計画行列を s.dd に作る。variance は、x の位置の分散(m²)。
func (s *Solver) difference(x *kf.State, variance float64) {
	d, cfg := &s.dd, s.cfg
	d.reset()
	for i := range s.tracks {
		for f := range s.nsig {
			s.tracks[i].signal[f].CodeRes, s.tracks[i].signal[f].PhaseRes = 0, 0
		}
	}
	r := position(x)
	bl, pos, posRef := s.baseline(r), r.Geodetic(), s.ref.Geodetic()
	air := make([]slant, len(s.pairs))
	for i := range s.pairs {
		p, a := &s.pairs[i], &air[i]
		if cfg.Iono == config.IonoEstimate {
			a.iono = (model.IonosphereMapping(pos, p.rover.azel) + model.IonosphereMapping(posRef, p.base.azel)) / 2
		}
		if cfg.Trop.Estimated() {
			var t1, t2 float64
			t1, a.dx[rover] = s.wet(x, rover, pos, p.rover.azel)
			t2, a.dx[base] = s.wet(x, base, posRef, p.base.azel)
			a.trop = t1 - t2
		}
	}
	first := 0
	if !s.amb {
		first = s.nsig
	}
	for g := range numGroups {
		for j := first; j < 2*s.nsig; j++ {
			ref := -1 // 仰角が最も高い衛星
			for i := range s.pairs {
				if p := &s.pairs[i]; p.group == g && s.valid(p, j) && (ref < 0 || p.rover.azel.El >= s.pairs[ref].rover.azel.El) {
					ref = i
				}
			}
			if ref < 0 {
				continue
			}
			d.block = append(d.block, 0)
			for i := range s.pairs {
				if p := &s.pairs[i]; i != ref && p.group == g && s.valid(p, j) {
					s.double(x, &s.pairs[ref], p, &air[ref], &air[i], j, bl)
				}
			}
		}
	}
	if cfg.Mode == config.MovingBase && cfg.BaseLen > 0 && variance <= square(maxNonlinear*bl) {
		d.block = append(d.block, 0)
		var h [3]kf.Coef
		for i := range h {
			h[i] = kf.Coef{Key: keyPos + kf.Key(i), H: (r[i] - s.ref[i]) / bl}
		}
		d.add(cfg.BaseLen-bl, 0, square(cfg.BaseSig), h[:])
	}
}

// valid は、観測 j(位相、擬似距離の順)を二重差に使えるかどうかを返す。位相の無い信号の擬似距離と、
// 反射波とみなした衛星は使わない。
func (s *Solver) valid(p *pair, j int) bool {
	ok := func(j int) bool { return p.rover.res[j] != 0 && p.base.res[j] != 0 }
	return !p.track.reflected && ok(j) && (j < s.nsig || ok(j-s.nsig))
}

// mapping は、対流圏の写像関数の乾燥分と湿潤分を返す。
func (s *Solver) mapping(t gtime.Time, pos coord.Geodetic, a coord.AzEl) (dry, wet float64) {
	if s.cfg.TropMap == config.TropGMF {
		geoid, _ := coord.EmbeddedGeoid.Height(pos)
		return model.GlobalMapping(t, pos, geoid, a)
	}
	return model.TroposphereMapping(t, pos, a)
}

// wet は、推定した湿潤遅延(m)と、状態に対する微分を返す。
func (s *Solver) wet(x *kf.State, site int, pos coord.Geodetic, a coord.AzEl) (d float64, dx [3]float64) {
	_, m := s.mapping(s.time, pos, a)
	k := keyTroposphere(site)
	zenith := x.X(k)
	if s.cfg.Trop == config.TropZTDGrad && a.El > 0 {
		cot := 1 / math.Tan(a.El)
		n, e := m*cot*math.Cos(a.Az), m*cot*math.Sin(a.Az)
		m += float64(n*x.X(k+1)) + float64(e*x.X(k+2))
		dx[1], dx[2] = n*zenith, e*zenith
	}
	dx[0] = m
	return m * zenith, dx
}

// double は、衛星 a を基準にした衛星 b の、観測 j の二重差を加える。bl は基線の長さ(m)。
func (s *Solver) double(x *kf.State, a, b *pair, airA, airB *slant, j int, bl float64) {
	cfg := s.cfg
	f, code := j, false
	if j >= s.nsig {
		f, code = j-s.nsig, true
	}
	v := (a.rover.res[j] - a.base.res[j]) - (b.rover.res[j] - b.base.res[j])
	var row [16]kf.Coef
	h := row[:0]
	for i := range a.rover.los {
		h = append(h, kf.Coef{Key: keyPos + kf.Key(i), H: -a.rover.los[i] + b.rover.los[i]})
	}
	if cfg.Iono == config.IonoEstimate {
		sign := -1.0
		if code {
			sign = 1
		}
		da := sign * airA.iono * square(gnss.FreqL1/a.rover.freq[f])
		db := sign * airB.iono * square(gnss.FreqL1/b.rover.freq[f])
		ka, kb := keyIonosphere(a.sat), keyIonosphere(b.sat)
		v -= float64(da*x.X(ka)) - float64(db*x.X(kb))
		h = append(h, kf.Coef{Key: ka, H: da}, kf.Coef{Key: kb, H: -db})
	}
	if cfg.Trop.Estimated() {
		v -= airA.trop - airB.trop
		n := 1
		if cfg.Trop == config.TropZTDGrad {
			n = 3
		}
		for k := range n {
			h = append(h, kf.Coef{Key: keyTroposphere(rover) + kf.Key(k), H: airA.dx[rover][k] - airB.dx[rover][k]},
				kf.Coef{Key: keyTroposphere(base) + kf.Key(k), H: -(airA.dx[base][k] - airB.dx[base][k])})
		}
	}
	if !code {
		la, lb := 1.0, 1.0 // 状態の単位(m)
		if cfg.Iono != config.IonoFree {
			la, lb = coord.C/a.rover.freq[f], coord.C/b.rover.freq[f]
		}
		ka, kb := keyBias(a.sat, f), keyBias(b.sat, f)
		v -= float64(la*x.X(ka)) - float64(lb*x.X(kb))
		h = append(h, kf.Coef{Key: ka, H: la}, kf.Coef{Key: kb, H: -lb})
	}

	ga, gb := &a.track.signal[f], &b.track.signal[f]
	if code {
		gb.CodeRes = v
	} else {
		gb.PhaseRes = v
	}
	if cfg.MaxInno > 0 && math.Abs(v) > cfg.MaxInno {
		if !code {
			ga.NumRej++
			gb.NumRej++
		}
		return
	}
	if code {
		ga.Valid, gb.Valid = true, true
	}
	s.dd.add(v, s.variance(a, f, code, bl), s.variance(b, f, code, bl), h)
}

// variance は、両局の差の観測誤差の分散(m²)を返す。
func (s *Solver) variance(p *pair, f int, code bool, bl float64) float64 {
	c := &s.cfg.Noise
	fact := 1.0
	if code {
		if fact = 0; f < len(c.CodePhase) {
			fact = c.CodePhase[f]
		}
		if fact <= 0 {
			fact = c.CodePhase[0]
		}
	}
	switch p.sat.System() {
	case gnss.GLONASS:
		fact *= glonassFact
	case gnss.SBAS:
		fact *= sbasFact
	}
	v := square(fact*c.Phase) + square(fact*c.PhaseEl/math.Sin(p.rover.azel.El)) + square(c.PhaseBL*bl/1e4)
	if s.cfg.Iono == config.IonoFree {
		v *= freeFact
	}
	if s.cfg.NLOS {
		v *= snrFactor(p.rover.Signal[f].SNRdB(), code)
	}
	return 2*v + square(coord.C*s.cfg.Clock.Stability*s.age)
}
