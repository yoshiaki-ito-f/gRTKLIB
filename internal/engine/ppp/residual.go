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
)

const (
	tropStd     = 0.3  // 対流圏のモデルの誤差(m)
	tropEstStd  = 0.01 // 対流圏を推定するときの、写像などの誤差(m)
	ionoRatio   = 0.5  // 放送の電離層モデルの、遅延に対する誤差の割合
	humidity    = 0.7
	glonassStd  = 0.6 // GLONASS の符号の、衛星ごとの偏り(m)
	glonassFact = 1.5 // GPS に対する観測誤差の比
	sbasFact    = 3.0
	freeFact    = 3.0 // 電離層フリー結合による誤差の拡大
)

// delays は、アンテナによる距離の変化(m)。添字は gnss.AntennaIndex。
type delays = [model.NumAntennaFreq]float64

func (s *Solver) satelliteDelay(o *observation, rcv coord.ECEF) (d delays) {
	if s.cfg.SatPCV && o.antenna != nil {
		if nadir, ok := model.NadirAngle(o.orbit.Pos, rcv); ok {
			d = o.antenna.SatelliteDelay(nadir)
		}
	}
	return d
}

func (s *Solver) receiverDelay(a coord.AzEl) delays {
	return s.rcv.ReceiverDelay(s.tab.Delta, a, s.cfg.RcvPCV)
}

// correct は、アンテナ、位相の巻き込み、バイアスを補正した位相と擬似距離(m)を返す。
// 使わないものは 0 になる。
func (s *Solver) correct(o *observation, a coord.AzEl, sat, rcv delays, windup float64) (l, p [maxFreq]float64) {
	for f := range s.nfreq {
		g, fr, k := &o.Signal[f], o.freq[f], o.antIndex[f]
		if fr == 0 || g.Phase == 0 || g.Range == 0 || k < 0 || s.weak(g, a.El) {
			continue
		}
		l[f] = float64(g.Phase*coord.C)/fr - sat[k] - rcv[k] - float64(windup*coord.C)/fr
		p[f] = g.Range - sat[k] - rcv[k]
		l[f], p[f] = s.bias.apply(o.Sat, g.Code, l[f], p[f])
	}
	return l, p
}

// weak は、信号強度が下限を下回るかどうかを返す。下限の表は、MALIB の PPP と同じく、信号名の
// 周波数の番号(L1 なら 1)で選ぶ。このため L1 には L2 の表、L2 には L5 の表が当たる。
func (s *Solver) weak(g *gnss.Signal, el float64) bool {
	k := g.Code.Band()
	return s.cfg.SNRMaskOn[0] && k < len(s.cfg.SNRMask) && s.cfg.SNRMask[k].Masked(el, g.SNRdB())
}

// ionoFree は、第1と第2周波数の電離層フリー結合を返す。
func (o *observation) ionoFree(v [maxFreq]float64) float64 {
	f1, f2 := square(o.freq[0]), square(o.freq[1])
	if f1 == 0 || f2 == 0 || v[0] == 0 || v[1] == 0 {
		return 0
	}
	return float64(f1/(f1-f2)*v[0]) + float64(-f2/(f1-f2)*v[1])
}

// noiseVar は、観測誤差の分散(m²)を返す。
func (s *Solver) noiseVar(sys gnss.System, el float64, f int, code bool) float64 {
	fact := 1.0
	if code {
		fact = s.cfg.Noise.CodePhase[min(f, 1)]
	}
	switch sys {
	case gnss.GLONASS:
		fact *= glonassFact
	case gnss.SBAS:
		fact *= sbasFact
	}
	if s.cfg.Iono == config.IonoFree {
		fact *= freeFact
	}
	v := square(fact*s.cfg.Noise.Phase) + square(fact*s.cfg.Noise.PhaseEl/math.Sin(el))
	return v
}

// stage は、残差を計算する段階。
type stage bool

const (
	prefit  stage = false // 観測更新の前
	postfit stage = true  // 後
)

// measurement は、1回の軌道と時計による観測モデル。
type measurement struct {
	s    *Solver
	nav  navstore.View
	time gtime.Time
	disp coord.ECEF // 潮汐による変位
}

// residuals は、状態 x での残差を求める。更新の前なら、観測を s.kobs に作る。後なら、残差が
// 最も大きく外れた衛星を1機除き、除いたときに false を返す。
func (m *measurement) residuals(x *kf.State, st stage) bool {
	s := m.s
	s.kobs.Reset()
	dual := 0
	for i := range s.obs {
		o := &s.obs[i]
		for f := range s.nfreq {
			o.track.signal[f].Valid = false
		}
		if o.Signal[0].Phase != 0 && o.Signal[1].Phase != 0 {
			dual++
		}
	}
	if dual <= minDual {
		return false
	}
	r := position(x)
	for i := range r {
		r[i] += m.disp[i]
	}
	w := m.at(x, r)
	for i := range s.obs {
		w.satellite(&s.obs[i], st)
	}
	if st == postfit {
		if w.worst != nil {
			w.worst.excluded = true
			w.worst.track.reject(w.worstCode)
			return false
		}
		return true
	}
	if s.assist {
		s.iono.constrain(s, x, w.pos, r)
	}
	return true
}

func (t *track) reject(code bool) {
	k := 0
	if code {
		k = 1
	}
	t.signal[k].NumRej++
}

// modelAt は、1つの状態での観測モデル。
type modelAt struct {
	*measurement
	x     *kf.State
	r     coord.ECEF
	pos   coord.Geodetic
	geoid float64
	dry   float64 // 天頂の静水圧遅延(m)

	worst     *observation // 残差が最も大きく外れた観測
	worstCode bool
	worstRes  float64
}

func (m *measurement) at(x *kf.State, r coord.ECEF) *modelAt {
	w := &modelAt{measurement: m, x: x, r: r, pos: r.Geodetic()}
	if m.s.cfg.Trop.Estimated() {
		w.dry = model.Saastamoinen(w.pos, coord.AzEl{El: math.Pi / 2}, 0)
		if m.s.cfg.TropMap == config.TropGMF {
			w.geoid, _ = coord.EmbeddedGeoid.Height(w.pos)
		}
	}
	return w
}

// troposphere は、対流圏遅延(m)、その分散、状態に対する微分を返す。
func (w *modelAt) troposphere(a coord.AzEl) (d, variance float64, dx [3]float64, ok bool) {
	switch c := w.s.cfg; c.Trop {
	case config.TropSaastamoinen:
		return model.Saastamoinen(w.pos, a, humidity), tropStd * tropStd, dx, true
	case config.TropZTD, config.TropZTDGrad:
		var dry, wet float64
		if c.TropMap == config.TropGMF {
			dry, wet = model.GlobalMapping(w.time, w.pos, w.geoid, a)
		} else {
			dry, wet = model.TroposphereMapping(w.time, w.pos, a)
		}
		zwd := w.x.X(keyTrop) - w.dry
		if a.El > 0 {
			cot := 1 / math.Tan(a.El)
			n, e := wet*cot*math.Cos(a.Az), wet*cot*math.Sin(a.Az)
			if c.Trop == config.TropZTDGrad {
				wet += float64(n*w.x.X(keyTrop+1)) + float64(e*w.x.X(keyTrop+2))
			}
			dx[1], dx[2] = n*zwd, e*zwd
		}
		dx[0] = wet
		return float64(dry*w.dry) + float64(wet*zwd), tropEstStd * tropEstStd, dx, true
	}
	return 0, 0, dx, false
}

// ionosphere は、L1 の電離層遅延(m)と分散を返す。推定するときは天頂方向の値。
func (w *modelAt) ionosphere(o *observation) (d, variance float64, ok bool) {
	switch w.s.cfg.Iono {
	case config.IonoEstimate:
		return w.x.X(keyIonosphere(o.Sat)), 0, true
	case config.IonoFree:
		return 0, 0, true
	case config.IonoBroadcast:
		d = model.Klobuchar(o.Time, &w.nav.Params().Iono.GPS, w.pos, o.azel)
		return d, square(d * ionoRatio), true
	case config.IonoIONEX:
		if w.s.tab.TEC != nil {
			return w.s.tab.TEC.Delay(o.Time, w.pos, o.azel)
		}
	}
	return 0, 0, false
}

// visible は、衛星が見える範囲にあり、除外されていないかどうかを返す。
func (w *modelAt) visible(o *observation) (dist float64, los coord.ECEF, ok bool) {
	s := w.s
	dist, los, ok = coord.Range(o.orbit.Pos, w.r)
	if !ok {
		return 0, los, false
	}
	o.azel = w.pos.AzEl(los)
	ok = o.azel.El >= s.cfg.ElMask && !s.tab.Mask.Masked(w.r, o.azel) && o.system != gnss.NoSystem &&
		o.track.used && !s.sel.Excluded(o.Sat, o.orbit.Var, o.orbit.Health) && !s.tab.Exclusions.Excluded(o.Time, o.Sat)
	return dist, los, ok
}

// satellite は、1機の衛星の残差と計画行列を求める。
func (w *modelAt) satellite(o *observation, st stage) {
	s, x, cfg := w.s, w.x, w.s.cfg
	dist, los, ok := w.visible(o)
	if !ok || o.excluded {
		o.excluded = true
		return
	}
	trop, tropVar, dtrop, ok1 := w.troposphere(o.azel)
	ion, ionoVar, ok2 := w.ionosphere(o)
	if !ok1 || !ok2 {
		return
	}
	if cfg.Windup != config.WindupOff {
		if !o.attOK {
			return
		}
		if o.track.windup, ok = model.PhaseWindup(o.orbit.Pos, w.r, &o.attitude, o.track.windup); !ok {
			return
		}
	}
	l, p := s.correct(o, o.azel, s.satelliteDelay(o, w.r), s.receiverDelay(o.azel), o.track.windup)
	free := cfg.Iono == config.IonoFree
	if free {
		l[0], p[0] = o.ionoFree(l), o.ionoFree(p)
	}
	clk := kf.Key(o.system.ClockIndex())
	mapping := model.IonosphereMapping(w.pos, o.azel)
	base := cfg.Noise.URARatio * o.orbit.Var
	weight := cfg.Weight(o.Sat.System())
	limit := rejSigma
	if s.tt > cfg.Interval {
		limit *= math.Abs(s.tt / cfg.Interval)
	}

	var row [16]kf.Coef
	for j := range 2 * s.nsig {
		f, code := j/2, j%2 == 1
		y := l[f]
		if code {
			y = p[f]
		}
		if y == 0 {
			continue
		}
		scale := 0.0 // 天頂方向の L1 の遅延に対する、この観測の電離層遅延の比
		if !free {
			scale = square(gnss.FreqL1/o.freq[f]) * mapping
			if !code {
				scale *= -1
			}
		}
		h := append(row[:0], kf.Coef{Key: keyPos, H: -los[0]}, kf.Coef{Key: keyPos + 1, H: -los[1]}, kf.Coef{Key: keyPos + 2, H: -los[2]},
			kf.Coef{Key: keyClock + clk, H: 1})
		if cfg.Trop.Estimated() {
			h = append(h, kf.Coef{Key: keyTrop, H: dtrop[0]})
			if cfg.Trop == config.TropZTDGrad {
				h = append(h, kf.Coef{Key: keyTrop + 1, H: dtrop[1]}, kf.Coef{Key: keyTrop + 2, H: dtrop[2]})
			}
		}
		if cfg.Iono == config.IonoEstimate {
			if ion == 0 {
				continue
			}
			h = append(h, kf.Coef{Key: keyIonosphere(o.Sat), H: scale})
		}
		var group, bias, band float64 // BeiDou-2 の偏り、位相バイアス、第3と第4周波数の偏り
		factor := 1.0
		if code {
			if s.beidou2Bias() && o.beidou2 >= 0 {
				k := keyBeiDou2 + kf.Key(o.beidou2)
				group = x.X(k)
				h = append(h, kf.Coef{Key: k, H: 1})
			}
			if f >= 2 {
				k := keyBand3 + kf.Key((f-2)*gnss.NumClocks) + clk
				band = x.X(k)
				h = append(h, kf.Coef{Key: k, H: 1})
			}
			if g := &o.Signal[f]; weight != nil && o.azel.El > 0 && g.SNR > 0 {
				if factor = weight.Factor(o.Sat.System(), g.Code, o.azel.El, g.SNRdB()); factor == 0 {
					continue
				}
			}
		} else {
			k := keyBias(o.Sat, f)
			if bias = x.X(k); bias == 0 {
				continue
			}
			h = append(h, kf.Coef{Key: k, H: 1})
		}

		v := y - (dist + x.X(keyClock+clk) - float64(coord.C*o.orbit.Clock) + trop + float64(scale*ion) + group + bias + band)
		sig := &o.track.signal[f]
		if code {
			sig.CodeRes = v
		} else {
			sig.PhaseRes = v
		}
		variance := (s.noiseVar(o.system, o.azel.El, f, code) + tropVar + float64(square(scale)*ionoVar) + base) * factor
		if o.system == gnss.GLONASS && code {
			variance += glonassStd * glonassStd
		}
		if st == prefit {
			if cfg.MaxInno > 0 && math.Abs(v) > cfg.MaxInno {
				o.excluded = true
				o.track.reject(code)
				continue
			}
			s.kobs.Add(v, variance, h...)
		} else if math.Abs(v) > math.Sqrt(variance)*limit && math.Abs(v) > math.Abs(w.worstRes) {
			w.worst, w.worstCode, w.worstRes = o, code, v
		}
		if !code {
			sig.Valid = true
		}
	}
}
