package ppp

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// 状態の番号。使わないものには場所をとらない。並びは MALIB と同じ。
const (
	keyPos     kf.Key = 0 // 位置、速度、加速度
	keyClock          = keyPos + 9
	keyTrop           = keyClock + gnss.NumClocks // 天頂遅延と、北、東の勾配
	keyIono           = keyTrop + 3
	keyBeiDou2        = keyIono + gnss.MaxSat
	keyBand3          = keyBeiDou2 + 3 // 第3周波数の符号の、受信機の偏り
	keyBand4          = keyBand3 + gnss.NumClocks
	keyPhase          = keyBand4 + gnss.NumClocks
	numKeys           = int(keyPhase) + maxFreq*gnss.MaxSat
)

func keyIonosphere(s gnss.Sat) kf.Key       { return keyIono + kf.Key(s) - 1 }
func keyBias(s gnss.Sat, f int) kf.Key      { return keyPhase + kf.Key(gnss.MaxSat*f) + kf.Key(s) - 1 }
func position(s *kf.State) coord.ECEF       { return vector(s, keyPos) }
func (s *Solver) beidou2Bias() bool         { return s.cfg.Systems.Has(gnss.BeiDou) && s.cfg.Signals.BDS2Bias }
func (s *Solver) noise(prn float64) float64 { return float64(prn*prn) * math.Abs(s.tt) }

func vector(s *kf.State, k kf.Key) coord.ECEF {
	return coord.ECEF{s.X(k), s.X(k + 1), s.X(k + 2)}
}

// predict は、位置と対流圏の状態を、このエポックまで進める。sol は単独測位の解。
func (s *Solver) predict(sol *solution.Solution) {
	x, c := s.state, &s.cfg.Noise
	set := func(k kf.Key, v [3]float64, variance float64) {
		for i := range v {
			x.Init(k+kf.Key(i), v[i], variance)
		}
	}
	first := position(x).Norm() <= 0
	switch {
	case s.cfg.Dynamics == config.Accel:
		if first || vector(x, keyPos+3).Norm() < staticVel && vector(x, keyPos+6).Norm() < staticAcc {
			set(keyPos, sol.Pos, posVar)
			set(keyPos+3, sol.Vel, velVar)
			set(keyPos+6, [3]float64{tiny, tiny, tiny}, accVar)
			break
		}
		if !x.Move(keyPos, s.tt) {
			break
		}
		q := position(x).Geodetic().CovToECEF(coord.Mat3{0: s.noise(c.PrnAccelH), 4: s.noise(c.PrnAccelH), 8: s.noise(c.PrnAccelV)})
		for i := range kf.Key(3) {
			for j := range kf.Key(3) {
				x.AddCov(keyPos+6+i, keyPos+6+j, q[i+3*j])
			}
		}
	case s.cfg.Mode == config.PPPFixed:
		r, _ := s.cfg.Antenna[0].Fixed()
		set(keyPos, r, fixedVar)
	case s.cfg.Mode == config.PPPStatic:
		if first {
			set(keyPos, sol.Pos, posVar)
		}
		for i := range kf.Key(3) {
			x.AddVar(keyPos+i, s.noise(c.PrnPos))
		}
	default:
		set(keyPos, sol.Pos, posVar)
	}

	if !s.cfg.Trop.Estimated() {
		return
	}
	grad := s.cfg.Trop == config.TropZTDGrad
	if x.X(keyTrop) == 0 {
		x.Init(keyTrop, model.ZenithDelay(sol.Time, sol.Pos.Geodetic()), ztdVar)
		if grad {
			x.Init(keyTrop+1, tiny, gradVar)
			x.Init(keyTrop+2, tiny, gradVar)
		}
		return
	}
	x.AddVar(keyTrop, s.noise(c.PrnTrop))
	if grad {
		x.AddVar(keyTrop+1, s.noise(c.PrnTrop*0.1))
		x.AddVar(keyTrop+2, s.noise(c.PrnTrop*0.1))
	}
}

// predictSignals は、時計、受信機の偏り、電離層、位相バイアスを進める。
func (s *Solver) predictSignals(x *kf.State, sol *solution.Solution, reset bool) {
	for i := range sol.ClockBias { // 時計はエポックごとに初期化する
		v := sol.ClockBias[0]
		if i > 0 && s.cfg.Eph != config.EphPrecise {
			v += sol.ClockBias[i]
		}
		x.Init(keyClock+kf.Key(i), coord.C*v, clockVar)
	}
	drift := func(k kf.Key, n int, noise float64) {
		for i := range kf.Key(n) {
			if x.X(k+i) == 0 || reset {
				x.Init(k+i, tiny, rcvVar)
			} else {
				x.AddVar(k+i, noise)
			}
		}
	}
	if s.beidou2Bias() {
		drift(keyBeiDou2, 3, 0)
	}
	if s.nsig >= 3 {
		drift(keyBand3, gnss.NumClocks, s.noise(s.cfg.Noise.PrnIFB))
	}
	if s.nsig >= 4 {
		drift(keyBand4, gnss.NumClocks, s.noise(s.cfg.Noise.PrnIFB))
	}
	pos := sol.Pos.Geodetic()
	if s.cfg.Iono == config.IonoEstimate {
		s.predictIonosphere(x, sol.Pos, pos, reset)
	}
	s.predictBias(x, pos, reset)
}

func (s *Solver) predictIonosphere(x *kf.State, rcv coord.ECEF, pos coord.Geodetic, reset bool) {
	for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
		if float64(s.tracks[i].signal[0].Outage) > s.maxGap {
			x.Drop(keyIonosphere(i))
		}
	}
	for i := range s.obs {
		o := &s.obs[i]
		k, g := keyIonosphere(o.Sat), &o.track.signal
		if x.X(k) != 0 && g[0].changed == 0 && g[1].changed == 0 && !reset {
			sinel := math.Sin(max(o.track.azel.El, 5*coord.Deg))
			x.AddVar(k, s.noise(s.cfg.Noise.PrnIono/sinel))
			continue
		}
		_, p := s.correct(o, o.track.azel, s.satelliteDelay(o, rcv), s.receiverDelay(o.track.azel), o.track.windup)
		if p[0] == 0 || p[1] == 0 || o.freq[0] == 0 || o.freq[1] == 0 {
			continue
		}
		v := (p[0] - p[1]) / (square(gnss.FreqL1/o.freq[0]) - square(gnss.FreqL1/o.freq[1]))
		x.Init(k, v/model.IonosphereMapping(pos, o.track.azel), ionVar)
	}
}

// maxPhaseJump は、位相と擬似距離の差の、全衛星に共通の変化の上限(s)。
const maxPhaseJump = 0.0005

func (s *Solver) predictBias(x *kf.State, pos coord.Geodetic, reset bool) {
	drop := s.cfg.AR.Mode == config.ARInstantaneous
	if s.cfg.ClockJump { // 日の変わり目
		_, tow := s.obs[0].Time.GPS()
		drop = drop || int(math.Floor(float64(tow*10)+0.5))%864000 == 0
	}
	bias, renew := make([]float64, len(s.obs)), make([]bool, len(s.obs))
	for f := range s.nsig {
		for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
			if drop || s.tracks[i].signal[f].Outage > s.cfg.AR.MaxOut {
				s.end(x, i, f)
			}
		}
		offset, n := 0.0, 0
		for i := range s.obs {
			o := &s.obs[i]
			g := &o.track.signal
			var none [model.NumAntennaFreq]float64 // アンテナの補正は、差をとると消える
			l, p := s.correct(o, o.track.azel, none, none, 0)
			bias[i], renew[i] = 0, false
			if s.cfg.Iono == config.IonoFree {
				lc, pc := o.ionoFree(l), o.ionoFree(p)
				bias[i] = lc - pc
				renew[i] = (g[0].Slip|g[1].Slip) != 0 || (g[0].changed|g[1].changed)&(discontinuityChanged|phaseSourceChanged) != 0
			} else if l[f] != 0 && p[f] != 0 {
				renew[i] = g[f].Slip != 0 || g[f].changed != 0
				if o.Signal[0].Range == 0 || o.Signal[1].Range == 0 || o.freq[0] == 0 || o.freq[1] == 0 {
					continue
				}
				ion := 0.0
				if s.cfg.Iono == config.IonoEstimate {
					ion = x.X(keyIonosphere(o.Sat)) * model.IonosphereMapping(pos, o.track.azel)
				}
				bias[i] = l[f] - p[f] + float64(2*ion*square(o.freq[0]/o.freq[f]))
			}
			if v := x.X(keyBias(o.Sat, f)); v != 0 && !renew[i] && bias[i] != 0 && !reset {
				offset += bias[i] - v
				n++
			}
		}
		if n >= 2 && math.Abs(offset/float64(n)) > maxPhaseJump*coord.C {
			if s.arcs != nil {
				s.arcs.Shift(x, offset/float64(n))
			}
			for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
				if k := keyBias(i, f); x.X(k) != 0 {
					x.Set(k, x.X(k)+offset/float64(n))
				}
			}
		}
		for i := range s.obs {
			o := &s.obs[i]
			k := keyBias(o.Sat, f)
			x.AddVar(k, s.noise(s.cfg.Noise.PrnBias))
			if bias[i] != 0 && (x.X(k) == 0 || renew[i] || reset) {
				s.end(x, o.Sat, f)
				x.Init(k, bias[i], biasVar)
				clear(o.track.holding[:])
			}
		}
	}
}
