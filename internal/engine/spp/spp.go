// Package spp は、擬似距離による単独測位と、ドップラーによる速度の推定を行う。
package spp

import (
	"errors"
	"fmt"
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/quality"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const (
	numParams = 3 + gnss.NumClocks // 位置と、系ごとの時計
	maxIter   = 10

	ionoOffStd   = 5.0 // 電離層を補正しないときの誤差(m)
	tropOffStd   = 3.0 // 対流圏を補正しないときの誤差(m)
	tropStd      = 0.3 // 対流圏のモデルの天頂での誤差(m)
	ionoStdRatio = 0.5 // 放送の電離層モデルの、遅延に対する誤差の割合
	codeBiasStd  = 0.3 // 符号バイアスの誤差(m)
	humidity     = 0.7
	codeFactor   = 100.0         // 搬送波位相に対する擬似距離の誤差の比
	minNoiseEl   = 5 * coord.Deg // 観測誤差の計算に使う仰角の下限
	clockConVar  = 0.01          // 観測の無い系の時計を 0 に拘束する分散(m²)
	minRAIMObs   = 6             // 故障衛星の検出に要る衛星の数
	maxRAIMRes   = 100.0         // 故障衛星を除いた残差の上限(m)
	posTolerance = 1e-4          // 位置の反復を終える変化(m)
	velTolerance = 1e-6          // 速度の反復を終える変化(m/s)
)

// ErrNoObservation は、観測が無いことを示す。
var ErrNoObservation = errors.New("no observations")

// Tables は、処理の間に変わらないデータ。どれも nil でよい。
type Tables struct {
	Antennas   *ephem.Antennas // 衛星のアンテナ
	TEC        *model.TECMaps
	Mask       *quality.Mask
	Exclusions *quality.Exclusions
}

// Satellite は、観測1つの処理の結果。
type Satellite struct {
	Used     bool // 解に使った
	AzEl     coord.AzEl
	Residual float64 // 擬似距離の残差(m)
}

// Solver は単独測位を行う。並行に使ってはならない。
type Solver struct {
	cfg    *config.Config
	tab    Tables
	sel    *gnss.Selection
	iono   config.IonoMode
	trop   config.TropMode
	ephOpt ephem.Options

	states     []ephem.State
	v, h, vars []float64
	sats       []Satellite
}

// New は Solver を作る。単独測位モードでなければ、相対測位や PPP の初期値に使う補正を選ぶ。
func New(cfg *config.Config, tab Tables) *Solver {
	s := &Solver{cfg: cfg, tab: tab, sel: cfg.Selection(), iono: cfg.Iono, trop: cfg.Trop}
	s.ephOpt = ephem.Options{Mode: cfg.Eph, Antennas: tab.Antennas}
	if cfg.Mode != config.Single {
		if cfg.Subopt != config.SubOff {
			s.ephOpt.Mode = config.EphBroadcast
		}
		s.iono, s.trop = config.IonoBroadcast, config.TropSaastamoinen
		// 反射波の多い場所では2周波のそろう衛星が少なく、電離層フリー結合は雑音も大きい。
		if cfg.NumFreq > 1 && !(cfg.NLOS && cfg.Mode.Relative()) {
			s.iono = config.IonoFree
		}
	}
	return s
}

// Solve は、1エポックの観測から解を求める。sol の位置を初期値に使い、結果で上書きする。
// 失敗したときの sol は、時刻だけが新しく、Status は None になる。
//
// 返す Satellite は観測と同じ並びで、次の Solve で上書きされる。解けなかったときも、
// 最後の反復での値が入る。
func (s *Solver) Solve(obs []gnss.Observation, nav navstore.View, sol *solution.Solution) ([]Satellite, error) {
	sol.Status = solution.None
	if len(obs) == 0 {
		return nil, ErrNoObservation
	}
	sol.Time = obs[0].Time
	s.states = ephem.Satellites(s.states, sol.Time, obs, nav, &s.ephOpt)
	s.sats = append(s.sats[:0], make([]Satellite, len(obs))...)

	err := s.position(obs, s.states, nav, sol, s.sats)
	if err != nil && len(obs) >= minRAIMObs && s.cfg.RAIM {
		if s.excludeFault(obs, nav, sol) {
			err = nil
		}
	}
	if err == nil {
		s.velocity(obs, nav, sol)
	}
	return s.sats, err
}

func square(x float64) float64 { return x * x }

// noise は、擬似距離の観測誤差の分散(m²)。
func (s *Solver) noise(el float64, sys gnss.System) float64 {
	factor := 1.0
	switch sys {
	case gnss.GLONASS:
		factor = 1.5
	case gnss.SBAS:
		factor = 3
	}
	v := codeFactor * codeFactor * (square(s.cfg.Noise.Phase) + square(s.cfg.Noise.PhaseEl)/math.Sin(max(el, minNoiseEl)))
	if s.iono == config.IonoFree {
		v *= 9
	}
	return factor * factor * v
}

// ionosphere は、L1 の電離層遅延(m)と分散を返す。
func (s *Solver) ionosphere(o *gnss.Observation, nav navstore.View, pos coord.Geodetic, a coord.AzEl) (d, variance float64, ok bool) {
	p := nav.Params()
	switch {
	case s.iono == config.IonoBroadcast:
		d = model.Klobuchar(o.Time, &p.Iono.GPS, pos, a)
		return d, square(d * ionoStdRatio), true
	case s.iono == config.IonoIONEX:
		if s.tab.TEC == nil {
			return 0, 0, false
		}
		return s.tab.TEC.Delay(o.Time, pos, a)
	case s.iono == config.IonoQZSS && p.Iono.QZSS != [8]float64{}:
		d = model.Klobuchar(o.Time, &p.Iono.QZSS, pos, a)
		return d, square(d * ionoStdRatio), true
	case s.iono == config.IonoOff:
		return 0, ionoOffStd * ionoOffStd, true
	}
	return 0, 0, true
}

// troposphere は、対流圏遅延(m)と分散を返す。
func (s *Solver) troposphere(pos coord.Geodetic, a coord.AzEl) (d, variance float64) {
	if s.trop == config.TropSaastamoinen || s.trop.Estimated() {
		return model.Saastamoinen(pos, a, humidity), square(tropStd / (math.Sin(a.El) + 0.1))
	}
	return 0, tropOffStd * tropOffStd
}

// pseudorange は、符号バイアスを補正した擬似距離(m)と、その補正の分散を返す。
func (s *Solver) pseudorange(o *gnss.Observation, nav navstore.View) (p, variance float64, ok bool) {
	s1, s2 := &o.Signal[0], &o.Signal[1]
	p1, p2 := s1.Range, s2.Range
	free := s.iono == config.IonoFree
	if p1 == 0 || free && p2 == 0 {
		return 0, 0, false
	}
	sys := o.Sat.SystemOf(s.tab.Antennas.Block(o.Sat))
	fcn, _ := nav.GLOChannel(o.Sat)
	gamma := square(gnss.Frequency(sys, s1.Code, fcn) / gnss.Frequency(sys, s2.Code, fcn))

	if b := nav.Biases(); b != nil && (sys == gnss.GPS || sys == gnss.GLONASS) {
		if s1.Code == code1C {
			p1 += b.DCB[o.Sat].P1C1
		}
		if s2.Code == code2C {
			p2 += b.DCB[o.Sat].P2C2
		}
	}
	tgd := nav.GroupDelay(o.Sat)
	for i := range tgd {
		tgd[i] *= coord.C
	}
	beidou := func() float64 { // B1 の群遅延
		switch s1.Code {
		case code2I:
			return tgd[0]
		case code1P:
			return tgd[2]
		}
		return tgd[2] + tgd[4]
	}
	bds := sys == gnss.BeiDou || sys == gnss.BeiDou2
	if free {
		p = p2 - float64(gamma*p1)
		if bds {
			p -= tgd[1] - float64(gamma*beidou())
		}
		p /= 1 - gamma
		return p, 0, isFinite(p)
	}
	switch {
	case sys == gnss.GPS || sys == gnss.QZSS:
		p1 -= tgd[0]
	case sys == gnss.GLONASS:
		p1 -= tgd[0] / (gamma - 1) // 第2周波数の観測が無ければ gamma は無限大で、補正しない
	case sys == gnss.Galileo:
		p1 -= tgd[1]
	case bds:
		p1 -= beidou()
	case sys == gnss.NavIC:
		p1 -= float64(square(gnss.Frequency(sys, s1.Code, 0)/gnss.FreqS) * tgd[0])
	}
	return p1, codeBiasStd * codeBiasStd, true
}

func isFinite(x float64) bool { return !math.IsInf(x, 0) && !math.IsNaN(x) }

var (
	code1C = gnss.ParseCode("1C")
	code2C = gnss.ParseCode("2C")
	code2I = gnss.ParseCode("2I")
	code1P = gnss.ParseCode("1P")
)

// residuals は、残差 v、計画行列 h、分散 vars を作り、観測の数を返す。
func (s *Solver) residuals(iter int, obs []gnss.Observation, st []ephem.State, nav navstore.View,
	x *[numParams]float64, sats []Satellite) (used int) {
	r := coord.ECEF(x[:3])
	pos := r.Geodetic()
	s.v, s.h, s.vars = s.v[:0], s.h[:0], s.vars[:0]
	var have [gnss.NumClocks]bool
	for i := range obs {
		sats[i] = Satellite{}
	}
	for i := 0; i < len(obs); i++ {
		o, e, out := &obs[i], &st[i], &sats[i]
		if i+1 < len(obs) && obs[i+1].Sat == o.Sat { // 重複した観測はどちらも使わない
			i++
			continue
		}
		if o.Sat == 0 || s.sel.Excluded(o.Sat, e.Var, e.Health) || s.tab.Exclusions.Excluded(o.Time, o.Sat) {
			continue
		}
		dist, los, ok := coord.Range(e.Pos, r)
		if !ok {
			continue
		}
		var ion, trp, ionVar, trpVar float64
		sys := o.Sat.SystemOf(s.tab.Antennas.Block(o.Sat))
		if iter > 0 { // 最初の反復では、位置がわからないので補正しない
			out.AzEl = pos.AzEl(los)
			if out.AzEl.El < s.cfg.ElMask || s.tab.Mask.Masked(r, out.AzEl) || s.snrMasked(o, out.AzEl.El) {
				continue
			}
			if ion, ionVar, ok = s.ionosphere(o, nav, pos, out.AzEl); !ok {
				continue
			}
			fcn, known := nav.GLOChannel(o.Sat)
			freq := gnss.Frequency(sys, o.Signal[0].Code, fcn)
			if freq == 0 || sys == gnss.GLONASS && !known {
				continue
			}
			f := square(gnss.FreqL1 / freq)
			ion, ionVar = ion*f, ionVar*f*f
			trp, trpVar = s.troposphere(pos, out.AzEl)
		}
		p, biasVar, ok := s.pseudorange(o, nav)
		if !ok {
			continue
		}
		weight := 1.0
		if w := s.cfg.Weight(o.Sat.System()); w != nil && out.AzEl.El > 0 && o.Signal[0].SNR > 0 {
			if weight = w.Factor(o.Sat.System(), o.Signal[0].Code, out.AzEl.El, o.Signal[0].SNRdB()); weight == 0 {
				continue
			}
		}
		clk := sys.ClockIndex()
		have[clk] = true
		res := p - (dist + x[3] - float64(coord.C*e.Clock) + ion + trp)
		row := [numParams]float64{-los[0], -los[1], -los[2], 1}
		if clk > 0 {
			res -= x[3+clk]
			row[3+clk] = 1
		}
		out.Used, out.Residual = true, res
		used++
		s.v = append(s.v, res)
		s.h = append(s.h, row[:]...)
		s.vars = append(s.vars, (s.noise(out.AzEl.El, sys)+e.Var+biasVar+ionVar+trpVar)*weight)
	}
	for i, ok := range have { // 観測の無い系の時計を拘束する
		if !ok {
			var row [numParams]float64
			row[3+i] = 1
			s.v, s.h, s.vars = append(s.v, 0), append(s.h, row[:]...), append(s.vars, clockConVar)
		}
	}
	return used
}

func (s *Solver) snrMasked(o *gnss.Observation, el float64) bool {
	if !s.cfg.SNRMaskOn[0] {
		return false
	}
	return s.cfg.SNRMask[0].Masked(el, o.Signal[0].SNRdB()) ||
		s.iono == config.IonoFree && s.cfg.SNRMask[1].Masked(el, o.Signal[1].SNRdB())
}

// position は、位置と時計を最小二乗で求める。
func (s *Solver) position(obs []gnss.Observation, st []ephem.State, nav navstore.View, sol *solution.Solution, sats []Satellite) error {
	var x, dx [numParams]float64
	var q [numParams * numParams]float64
	copy(x[:], sol.Pos[:])
	for iter := range maxIter {
		used := s.residuals(iter, obs, st, nav, &x, sats)
		n := len(s.v)
		if n < numParams {
			return fmt.Errorf("not enough satellites (%d)", used)
		}
		for i := range n {
			sig := math.Sqrt(s.vars[i])
			s.v[i] /= sig
			for k := range numParams {
				s.h[i*numParams+k] /= sig
			}
		}
		if err := mat.LeastSquares(s.h, s.v, numParams, n, dx[:], q[:]); err != nil {
			return fmt.Errorf("cannot solve least squares (%d satellites): %w", used, err)
		}
		for i := range x {
			x[i] += dx[i]
		}
		if mat.Norm(dx[:]) >= posTolerance {
			continue
		}
		at := func(i, j int) float32 { return float32(q[i+j*numParams]) }
		*sol = solution.Solution{
			Time:   obs[0].Time.Add(-x[3] / coord.C),
			Pos:    coord.ECEF(x[:3]),
			PosCov: solution.Cov{at(0, 0), at(1, 1), at(2, 2), at(1, 0), at(2, 1), at(2, 0)},
			NumSat: used,
		}
		for i := range sol.ClockBias {
			sol.ClockBias[i] = x[3+i] / coord.C
		}
		if err := s.validate(sats); err != nil {
			return err
		}
		sol.Status = solution.Single
		return nil
	}
	return fmt.Errorf("position did not converge in %d iterations", maxIter)
}

// validate は、残差のカイ二乗検定と、衛星の配置を確かめる。
func (s *Solver) validate(sats []Satellite) error {
	sum := mat.Dot(s.v, s.v)
	if n := len(s.v) - numParams; n > 0 && !s.cfg.NoChiTest {
		if limit := chiSquare[min(n, len(chiSquare))-1]; sum > limit {
			return fmt.Errorf("residuals too large (chi-square %.1f, limit %.1f)", sum, limit)
		}
	}
	var dirs []coord.AzEl
	for i := range sats {
		if sats[i].Used {
			dirs = append(dirs, sats[i].AzEl)
		}
	}
	if g := coord.ComputeDOP(dirs, s.cfg.ElMask).G; g <= 0 || g > s.cfg.MaxGDOP {
		return fmt.Errorf("poor satellite geometry (GDOP %.1f)", g)
	}
	return nil
}

// excludeFault は、1機ずつ除いて測位し、残差が最も小さいものを採用する。
func (s *Solver) excludeFault(obs []gnss.Observation, nav navstore.View, sol *solution.Solution) bool {
	best := maxRAIMRes
	found := false
	var trial solution.Solution
	o, st := make([]gnss.Observation, len(obs)-1), make([]ephem.State, len(obs)-1)
	sats := make([]Satellite, len(obs)-1)
	result := make([]Satellite, len(obs))
	for i := range obs {
		copy(o, obs[:i])
		copy(o[i:], obs[i+1:])
		copy(st, s.states[:i])
		copy(st[i:], s.states[i+1:])
		if s.position(o, st, nav, &trial, sats) != nil {
			continue
		}
		var sum float64
		n := 0
		for j := range sats {
			if sats[j].Used {
				sum += float64(sats[j].Residual * sats[j].Residual)
				n++
			}
		}
		rms := math.Sqrt(sum / float64(n))
		if n < minRAIMObs-1 || rms > best {
			continue
		}
		best, found, *sol = rms, true, trial
		result[i] = Satellite{AzEl: s.sats[i].AzEl}
		copy(result, sats[:i])
		copy(result[i+1:], sats[i:])
	}
	if found {
		copy(s.sats, result)
	}
	return found
}

// chiSquare は、自由度 1〜100 のカイ二乗分布の、上側確率 0.001 の点。
var chiSquare = [100]float64{
	10.8, 13.8, 16.3, 18.5, 20.5, 22.5, 24.3, 26.1, 27.9, 29.6,
	31.3, 32.9, 34.5, 36.1, 37.7, 39.3, 40.8, 42.3, 43.8, 45.3,
	46.8, 48.3, 49.7, 51.2, 52.6, 54.1, 55.5, 56.9, 58.3, 59.7,
	61.1, 62.5, 63.9, 65.2, 66.6, 68.0, 69.3, 70.7, 72.1, 73.4,
	74.7, 76.0, 77.3, 78.6, 80.0, 81.3, 82.6, 84.0, 85.4, 86.7,
	88.0, 89.3, 90.6, 91.9, 93.3, 94.7, 96.0, 97.4, 98.7, 100,
	101, 102, 103, 104, 105, 107, 108, 109, 110, 112,
	113, 114, 115, 116, 118, 119, 120, 122, 123, 125,
	126, 127, 128, 129, 131, 132, 133, 134, 135, 137,
	138, 139, 140, 142, 143, 144, 145, 147, 148, 149,
}

// velocity は、ドップラーから速度と時計の変化率を求める。求められなければ sol を変えない。
func (s *Solver) velocity(obs []gnss.Observation, nav navstore.View, sol *solution.Solution) {
	const n = 4
	var x, dx [n]float64
	var q [n * n]float64
	pos, r := sol.Pos.Geodetic(), sol.Pos
	for range maxIter {
		s.v, s.h = s.v[:0], s.h[:0]
		for i := range obs {
			o, st, a := &obs[i], &s.states[i], s.sats[i].AzEl
			fcn, _ := nav.GLOChannel(o.Sat)
			freq := gnss.Frequency(o.Sat.SystemOf(s.tab.Antennas.Block(o.Sat)), o.Signal[0].Code, fcn)
			if o.Signal[0].Doppler == 0 || freq == 0 || !s.sats[i].Used || st.Vel == (coord.ECEF{}) {
				continue
			}
			sinaz, cosaz := math.Sincos(a.Az)
			sinel, cosel := math.Sincos(a.El)
			e := pos.ToECEF(coord.ENU{sinaz * cosel, cosaz * cosel, sinel})
			rel := st.Vel.Sub(coord.ECEF(x[:3]))
			rate := mat.Dot(rel[:], e[:]) + float64(coord.EarthRate/coord.C*
				(float64(st.Vel[1]*r[0])+float64(st.Pos[1]*x[0])-float64(st.Vel[0]*r[1])-float64(st.Pos[0]*x[1])))
			sig := 1.0
			if s.cfg.Noise.Doppler > 0 {
				sig = s.cfg.Noise.Doppler * coord.C / freq
			}
			res := -float64(o.Signal[0].Doppler)*coord.C/freq - (rate + x[3] - float64(coord.C*st.ClockRate))
			s.v = append(s.v, res/sig)
			s.h = append(s.h, -e[0]/sig, -e[1]/sig, -e[2]/sig, 1/sig)
		}
		if mat.LeastSquares(s.h, s.v, n, len(s.v), dx[:], q[:]) != nil {
			return
		}
		for i := range x {
			x[i] += dx[i]
		}
		if mat.Norm(dx[:]) < velTolerance {
			sol.Vel, sol.ClockDrift = coord.ECEF(x[:3]), x[3]/coord.C
			at := func(i, j int) float32 { return float32(q[i+j*n]) }
			sol.VelCov = solution.Cov{at(0, 0), at(1, 1), at(2, 2), at(1, 0), at(2, 1), at(2, 0)}
			return
		}
	}
}
