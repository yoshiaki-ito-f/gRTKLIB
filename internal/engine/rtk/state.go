package rtk

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// 状態の番号。使わないものには場所をとらない。並びは MALIB と同じ。
const (
	keyPos   kf.Key = 0 // 位置、速度、加速度
	keyIono         = keyPos + 9
	keyTrop         = keyIono + gnss.MaxSat // 局ごとに、天頂の湿潤遅延と、北、東の勾配
	keyPhase        = keyTrop + 6
	numKeys         = int(keyPhase) + maxFreq*gnss.MaxSat
)

func keyIonosphere(s gnss.Sat) kf.Key  { return keyIono + kf.Key(s) - 1 }
func keyTroposphere(site int) kf.Key   { return keyTrop + kf.Key(3*site) }
func keyBias(s gnss.Sat, f int) kf.Key { return keyPhase + kf.Key(gnss.MaxSat*f) + kf.Key(s) - 1 }
func position(s *kf.State) coord.ECEF  { return vector(s, keyPos) }

func vector(s *kf.State, k kf.Key) coord.ECEF {
	return coord.ECEF{s.X(k), s.X(k + 1), s.X(k + 2)}
}

// noise は、前回からの時間での、過程雑音の分散を返す。
func (s *Solver) noise(prn float64) float64 { return float64(prn*prn) * math.Abs(s.tt) }

// predict は、状態をこのエポックまで進める。sol は単独測位の解。
func (s *Solver) predict(sol *solution.Solution) {
	s.predictPosition(sol)
	bl := s.baseline(position(s.state))
	if s.cfg.Iono == config.IonoEstimate {
		s.predictIonosphere(bl)
	}
	if s.cfg.Trop.Estimated() {
		s.predictTroposphere()
	}
	if s.amb {
		for i := range s.pairs {
			s.detectSlip(&s.pairs[i])
		}
		for f := range s.nsig {
			s.predictBias(f)
		}
	}
}

func (s *Solver) predictPosition(sol *solution.Solution) {
	x, c := s.state, &s.cfg.Noise
	set := func(k kf.Key, v [3]float64, variance float64) {
		for i := range v {
			x.Init(k+kf.Key(i), v[i], variance)
		}
	}
	if s.cfg.Mode == config.FixedPos {
		set(keyPos, s.sites[rover].Pos, fixedVar)
		return
	}
	accel := s.cfg.Dynamics == config.Accel
	reset := func() {
		set(keyPos, sol.Pos, posVar)
		if accel {
			set(keyPos+3, sol.Vel, velVar)
			set(keyPos+6, [3]float64{tiny, tiny, tiny}, accVar)
		}
	}
	first := position(x).Norm() <= 0
	if first {
		reset()
	}
	switch {
	case s.cfg.Mode == config.Static:
	case !accel:
		reset()
	case (x.Var(keyPos)+x.Var(keyPos+1)+x.Var(keyPos+2))/3 > posVar:
		reset()
	case x.Move(keyPos, s.tt):
		q := position(x).Geodetic().CovToECEF(coord.Mat3{0: s.noise(c.PrnAccelH), 4: s.noise(c.PrnAccelH), 8: s.noise(c.PrnAccelV)})
		for i := range kf.Key(3) {
			for j := range kf.Key(3) {
				x.AddCov(keyPos+6+i, keyPos+6+j, q[i+3*j])
			}
		}
	}
}

// predictIonosphere は、L1 の鉛直の電離層遅延の、両局の差を進める。大きさは基線の長さ bl(m)による。
func (s *Solver) predictIonosphere(bl float64) {
	x, scale := s.state, bl/1e4
	for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
		gap := true
		for f := range min(s.nsig, 2) {
			gap = gap && s.tracks[i].signal[f].Outage > ionoGap
		}
		if gap {
			x.Drop(keyIonosphere(i))
		}
	}
	for i := range s.pairs {
		p := &s.pairs[i]
		if k := keyIonosphere(p.sat); x.X(k) == 0 {
			x.Init(k, tiny, square(s.cfg.Noise.StdIono*scale))
		} else {
			x.AddVar(k, s.noise(s.cfg.Noise.PrnIono*scale*math.Cos(p.track.azel.El)))
		}
	}
}

func (s *Solver) predictTroposphere() {
	x, c := s.state, &s.cfg.Noise
	grad := s.cfg.Trop == config.TropZTDGrad
	for site := range 2 {
		k := keyTroposphere(site)
		if x.X(k) == 0 {
			x.Init(k, wetDelay, square(c.StdTrop))
			if grad {
				x.Init(k+1, tiny, gradVar)
				x.Init(k+2, tiny, gradVar)
			}
			continue
		}
		x.AddVar(k, s.noise(c.PrnTrop))
		if grad {
			x.AddVar(k+1, s.noise(c.PrnTrop*0.3))
			x.AddVar(k+2, s.noise(c.PrnTrop*0.3))
		}
	}
}

// single は、局の間の差を返す。どちらかが無ければ 0。
func single(a, b float64) float64 {
	if a == 0 || b == 0 {
		return 0
	}
	return a - b
}

// detectSlip は、受信機の知らせと、周波数の間の位相の差の変化から、サイクルスリップを見つける。
func (s *Solver) detectSlip(p *pair) {
	sig := &p.track.signal
	for site, o := range [2]*observation{p.rover, p.base} {
		for f := range s.nfreq {
			g, now := &sig[f], o.Signal[f].LLI
			if o.Signal[f].Phase == 0 || math.Abs(o.Time.Sub(g.seen[site])) < gtime.Tolerance {
				continue
			}
			// 受信機の知らせは「直前との間で切れた」ことを示す。時刻を遡るときは、前に処理した
			// (時刻では後の)エポックの知らせが、いまの位相との間の切れ目になる。
			slip, last := now, g.lli[site]
			if s.tt < 0 {
				slip = last
			}
			if (last^now)&gnss.LLIHalfCycle != 0 {
				slip |= gnss.LLISlip
			}
			g.lli[site] = now
			g.Slip |= slip & (gnss.LLISlip | gnss.LLIHalfCycle)
		}
	}
	carrier := func(f int) float64 { // 両局の差(m)
		if p.rover.freq[f] == 0 {
			return 0
		}
		return single(p.rover.Signal[f].Phase, p.base.Signal[f].Phase) * coord.C / p.rover.freq[f]
	}
	l0 := carrier(0)
	for f := 1; f < s.nfreq; f++ {
		l := carrier(f)
		if l0 == 0 || l == 0 {
			continue
		}
		g := &sig[f]
		if gf := l0 - l; gf != 0 {
			if g.gf != 0 && math.Abs(gf-g.gf) > s.cfg.SlipThres {
				sig[0].Slip |= gnss.LLISlip
				g.Slip |= gnss.LLISlip
			}
			g.gf = gf
		}
	}
	for f := range s.nfreq {
		sig[f].half = (p.rover.Signal[f].LLI|p.base.Signal[f].LLI)&gnss.LLIHalfCycle == 0
	}
}

// predictBias は、周波数 f の、位相バイアスの両局の差を進める。単位は cycle、電離層フリー結合では m。
func (s *Solver) predictBias(f int) {
	x, ar := s.state, &s.cfg.AR
	instant := ar.Mode == config.ARInstantaneous
	for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
		g, k := &s.tracks[i].signal[f], keyBias(i, f)
		g.Outage++
		expired := g.Outage > ar.MaxOut
		if expired && !instant {
			g.Lock = -ar.MinLock
			if x.X(k) != 0 {
				g.Outage = 0
			}
		}
		if instant || expired {
			s.end(i, f)
		}
	}
	bias := make([]float64, len(s.pairs))
	offset, n := 0.0, 0
	for i := range s.pairs {
		p := &s.pairs[i]
		k := keyBias(p.sat, f)
		x.AddVar(k, s.noise(s.cfg.Noise.PrnBias))
		slip := p.track.signal[f].Slip
		if s.cfg.Iono == config.IonoFree {
			slip |= p.track.signal[1].Slip
		}
		if slip&gnss.LLISlip != 0 && !instant {
			s.end(p.sat, f)
			p.track.signal[f].Lock = -ar.MinLock
		}
		if bias[i] = s.phaseMinusCode(p, f); bias[i] != 0 && x.X(k) != 0 {
			offset += bias[i] - x.X(k)
			n++
		}
	}
	if n > 0 { // 受信機時計の飛びなど、全衛星に共通の変化を吸収する
		if s.arcs != nil {
			s.arcs.Shift(x, offset/float64(n))
		}
		for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
			if k := keyBias(i, f); x.X(k) != 0 {
				x.Set(k, x.X(k)+offset/float64(n))
			}
		}
	}
	for i := range s.pairs {
		if k := keyBias(s.pairs[i].sat, f); bias[i] != 0 && x.X(k) == 0 {
			x.Init(k, bias[i], square(s.cfg.Noise.StdBias))
		}
	}
}

// phaseMinusCode は、位相と擬似距離の差の、両局の差を返す。求められなければ 0。
func (s *Solver) phaseMinusCode(p *pair, f int) float64 {
	diff := func(f int) (l, r, freq float64) {
		a, b := &p.rover.Signal[f], &p.base.Signal[f]
		return single(a.Phase, b.Phase), single(a.Range, b.Range), p.rover.freq[f]
	}
	l, r, freq := diff(f)
	if l == 0 || r == 0 || freq == 0 {
		return 0
	}
	if s.cfg.Iono != config.IonoFree {
		return l - float64(r*freq)/coord.C
	}
	l2, r2, freq2 := diff(1)
	if l2 == 0 || r2 == 0 || freq2 == 0 {
		return 0
	}
	c1, c2 := ionoFree(freq, freq2)
	return float64(c1*l*coord.C/freq) + float64(c2*l2*coord.C/freq2) - (float64(c1*r) + float64(c2*r2))
}

// ionoFree は、電離層フリー結合の係数を返す。
func ionoFree(f1, f2 float64) (c1, c2 float64) {
	d := square(f1) - square(f2)
	return square(f1) / d, -square(f2) / d
}
