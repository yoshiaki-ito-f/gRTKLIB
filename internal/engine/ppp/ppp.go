// Package ppp は、搬送波位相と SSR などの精密な補正による精密単独測位(PPP)を行う。
package ppp

import (
	"errors"
	"fmt"
	"math"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/arcs"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/pppar"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/spp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const (
	maxFreq  = pppar.MaxFreq
	maxIter  = 8   // 残差の大きい衛星を除いて解き直す回数の上限
	minSats  = 4   // 解とみなす衛星の数の下限
	minDual  = 6   // 2周波の位相がそろう衛星がこの数以下なら、解かない
	rejSigma = 4.0 // 更新後の残差の上限(標準偏差との比)

	posVar   = 60.0 * 60.0 // 状態の初期分散(m²)
	velVar   = 10.0 * 10.0
	accVar   = 10.0 * 10.0
	clockVar = 60.0 * 60.0
	ztdVar   = 0.12 * 0.12
	gradVar  = 0.01 * 0.01
	rcvVar   = 30.0 * 30.0 // 受信機の、第3、第4周波数と BeiDou-2 の偏り
	biasVar  = 60.0 * 60.0
	ionVar   = 60.0 * 60.0
	fixedVar = 1e-8
	tiny     = 1e-6 // 0 とみなされないための、状態の初期値

	staticVel = 0.1  // これより遅く、加速度も小さければ、動きの状態を初期化し直す(m/s)
	staticAcc = 0.01 // m/s²
)

// 解けない理由。
var (
	errFewSatellites = errors.New("not enough satellites with precise corrections and dual-frequency phase")
	errResidual      = errors.New("residuals stay too large after excluding satellites")
)

// Check は、PPP では解けない設定を調べる。
func Check(cfg *config.Config) error {
	switch {
	case cfg.NumFreq < 2:
		return errors.New("PPP needs two or more frequencies; set pos1-frequency to l1+2 or more")
	case cfg.Iono == config.IonoOff, cfg.Iono == config.IonoQZSS:
		return errors.New("PPP needs pos1-ionoopt to be brdc, dual-freq, est-stec or ionex-tec")
	case cfg.Trop == config.TropOff:
		return errors.New("PPP needs pos1-tropopt to be saas, est-ztd or est-ztdgrad")
	}
	if _, ok := cfg.Antenna[0].Fixed(); !ok && cfg.Mode == config.PPPFixed {
		return errors.New("ppp-fixed needs ant1-postype to be llh or xyz, and coordinates in ant1-pos1 to ant1-pos3")
	}
	return nil
}

// Tables は、処理の間に変わらないデータ。どれもゼロ値でよい。
type Tables struct {
	spp.Tables
	Receiver *model.Antenna // 受信機のアンテナ。nil なら位相特性を補正しない
	Delta    coord.ENU      // その偏心(m)
	ERP      *model.EarthRotation
	Ocean    *model.OceanLoading
	Station  string // 観測点の名前。受信機のバイアスを選ぶ
}

// signalTrack は、1つの信号の、エポックをまたいで持つ値。
type signalTrack struct {
	solution.SignalStatus
	changed   change  // 補正の供給元か位相の不連続の番号が変わった
	gf, mw    float64 // 前回の、第1周波数との線形結合(m)
	discont   int
	lli       gnss.LLI // 前回の受信機の知らせ
	phaseFrom source
	codeFrom  source
}

type change uint8

const (
	codeSourceChanged change = 1 << iota
	discontinuityChanged
	phaseSourceChanged
)

// track は、1つの衛星の、エポックをまたいで持つ値。
type track struct {
	used    bool       // 単独測位に使った
	azel    coord.AzEl // 単独測位の位置から見た方向
	windup  float64    // 位相の巻き込み(cycle)
	signal  [maxFreq]signalTrack
	arc     arcs.Arc              // いまの弧。電離層フリー結合だけで使う
	before  arcs.Arc              // このエポックを処理する前の弧
	holding [gnss.MaxSat + 1]bool // 整数の組として、すでに数えている相手
}

// observation は、1機の衛星の観測と、それに関する計算の途中の値。
type observation struct {
	*gnss.Observation
	track    *track
	system   gnss.System // BeiDou-2 と BeiDou-3 を区別する
	antenna  *model.Antenna
	beidou2  int // BeiDou-2 の軌道の種類(0〜2)。他は -1
	freq     [maxFreq]float64
	antIndex [maxFreq]int

	orbit    ephem.State
	attitude model.Attitude
	attOK    bool
	excluded bool       // 解に使わない
	azel     coord.AzEl // PPP の位置から見た方向
}

// Solver は、PPP の状態を持つ。並行に使ってはならない。
type Solver struct {
	cfg    *config.Config
	tab    *Tables
	rcv    *model.Antenna
	sel    *gnss.Selection
	bias   *biases
	iono   ionoConstraint
	arcs   *arcs.Store // 区間全体の整数を決めないなら nil
	ar     *pppar.Resolver
	assist bool    // 広域電離層補正で電離層の状態を拘束する
	nfreq  int     // 観測の周波数の数
	nsig   int     // 状態を持つ周波数の数。電離層フリー結合では 1
	maxGap float64 // 電離層の状態を捨てるまでのエポック数

	state   *kf.State // 実数の解
	fixed   *kf.State // 整数を決めた解
	updated *kf.State // 時間更新まで済んだ状態
	work    *kf.State
	filter  kf.Filter
	kobs    kf.Obs

	tracks     [gnss.MaxSat + 1]track
	obs        []observation
	orbits     []ephem.State
	arSats     []pppar.Satellite
	tt         float64 // 前回からの時間(s)
	role       navstore.Role
	substitute config.SubMode
	nfix       int // 続けて整数が決まった回数
	resolved   resolution
	stored     solution.Status // このエポックで更新した状態の、解の種類。更新していなければ None
}

// resolution は、整数を決めた段階。
type resolution int

const (
	floatOnly resolution = iota
	wideLane
	fullFix
)

// New は Solver を作る。
func New(cfg *config.Config, tab *Tables) *Solver {
	s := &Solver{cfg: cfg, tab: tab, sel: cfg.Selection(), bias: newBiases(cfg, tab.Station),
		iono: newIonoConstraint(cfg), assist: cfg.AR.IonoCorr && cfg.Iono == config.IonoEstimate, ar: pppar.New(cfg), nfreq: min(cfg.NumFreq, maxFreq)}
	if s.rcv = tab.Receiver; s.rcv == nil {
		s.rcv = new(model.Antenna)
	}
	s.nsig = s.nfreq
	if cfg.Iono == config.IonoFree {
		s.nsig = 1
	}
	s.maxGap = math.Trunc(option(cfg.PPPOpt, "-GAP_RESION=", 120))
	size := numKeys
	if cfg.AR.Session {
		size += arcs.MaxStored
		s.arcs = arcs.NewStore(kf.Key(numKeys))
	}
	for _, p := range []**kf.State{&s.state, &s.fixed, &s.updated, &s.work} {
		*p = kf.NewState(size)
	}
	return s
}

func square(x float64) float64 { return x * x }

// Solve は1エポックを処理する。sats と sol は、同じ観測による単独測位の結果で、sol を PPP の
// 解で上書きする。tt は前回からの時間(s)。解けなければ、理由を返す。
func (s *Solver) Solve(obs []gnss.Observation, sats []spp.Satellite, nav navstore.View, sol *solution.Solution, tt float64) error {
	s.tt, s.stored = tt, solution.None
	if s.assist {
		s.iono.update(sol.Pos, nav)
	}
	s.prepare(obs, sats, nav)
	s.predict(sol)

	// 主の補正で解けなければ、代替の補正で解き直す。
	s.role = navstore.Main
	err := s.run(nav, sol, s.cfg.Eph, s.substitute != config.SubOff)
	if sol.Status != solution.None {
		s.substitute = config.SubOff
	} else if sub := s.cfg.Subopt; sub != config.SubOff && len(obs) > 0 {
		eph := config.EphBroadcast
		if sub == config.SubRT {
			eph, s.role = s.cfg.Eph, navstore.Substitute
		}
		if err = s.run(nav, sol, eph, s.substitute != sub); sol.Status != solution.None {
			if sol.Status == solution.PPP {
				sol.Status = solution.DGPS
			}
			s.substitute = sub
		}
	}
	sol.Substitute = uint8(s.substitute)
	s.iono.last = sol.PosCov
	return err
}

var beidou2Blocks = [...]string{"BEIDOU-2G", "BEIDOU-2I", "BEIDOU-2M"}

// prepare は、観測ごとの変わらない値と、サイクルスリップなどの状態を用意する。
func (s *Solver) prepare(obs []gnss.Observation, sats []spp.Satellite, nav navstore.View) {
	for i := range s.tracks {
		t := &s.tracks[i]
		t.used = false
		t.before = t.arc
		for f := range s.nfreq {
			t.signal[f].Slip, t.signal[f].Fix, t.signal[f].Valid = 0, 0, false
			t.signal[f].Outage++
		}
	}
	s.obs = s.obs[:0]
	for i := range obs {
		o := observation{Observation: &obs[i], track: &s.tracks[obs[i].Sat], beidou2: -1}
		block := s.tab.Antennas.Block(o.Sat)
		o.system = o.Sat.SystemOf(block)
		if s.tab.Antennas != nil {
			o.antenna = s.tab.Antennas[o.Sat]
		}
		for k, p := range beidou2Blocks {
			if strings.HasPrefix(block, p) {
				o.beidou2 = k
			}
		}
		fcn, known := nav.GLOChannel(o.Sat)
		for f := range s.nfreq {
			c := o.Signal[f].Code
			if o.system != gnss.GLONASS || known {
				o.freq[f] = gnss.Frequency(o.system, c, fcn)
			}
			o.antIndex[f] = -1
			if c != 0 {
				if k := gnss.BandIndex(o.system, c.Band()); k >= 0 {
					o.antIndex[f] = gnss.AntennaIndex(o.system, k)
				}
			}
		}
		t := o.track
		t.used, t.azel = sats[i].Used, sats[i].AzEl
		t.signal[0].CodeRes, t.signal[0].PhaseRes = 0, 0
		if t.used {
			t.signal[0].CodeRes = sats[i].Residual
		}
		t.signal[0].SNR = o.Signal[0].SNR
		s.detectSlip(&o)
		if t.signal[0].Slip != 0 || t.signal[1].Slip != 0 {
			t.arc.Wide = arcs.Mean{}
		}
		s.obs = append(s.obs, o)
	}
}

const maxMWJump = 10.0 // 位相と擬似距離の結合の変化の上限(m)

// detectSlip は、受信機の知らせと、周波数の間の位相の差の変化から、サイクルスリップを見つける。
func (s *Solver) detectSlip(o *observation) {
	sig := &o.track.signal
	for f := range s.nfreq {
		g := &o.Signal[f]
		if g.Phase == 0 {
			continue
		}
		slip := g.LLI
		if s.tt < 0 { // 時刻を遡るときは、前に処理したエポックの知らせが、いまの位相との間の切れ目を示す
			slip = sig[f].lli
		}
		sig[f].lli = g.LLI
		if slip&gnss.LLISlip != 0 || g.LLI&gnss.LLIHalfCycle != 0 {
			sig[f].Slip = 1
		}
	}
	l0, f0, p0 := o.Signal[0].Phase, o.freq[0], o.Signal[0].Range
	for f := 1; f < s.nfreq; f++ {
		l, fr, p := o.Signal[f].Phase, o.freq[f], o.Signal[f].Range
		if f0 == 0 || fr == 0 || l0 == 0 || l == 0 {
			continue
		}
		check := func(last *float64, v, limit float64) {
			if v == 0 {
				return
			}
			if *last != 0 && math.Abs(v-*last) > limit {
				sig[0].Slip |= 1
				sig[f].Slip |= 1
			}
			*last = v
		}
		check(&sig[f].gf, (l0/f0-l/fr)*coord.C, s.cfg.SlipThres)
		if p0 != 0 && p != 0 {
			check(&sig[f].mw, (l0-l)*coord.C/(f0-fr)-(float64(f0*p0)+float64(fr*p))/(f0+fr), maxMWJump)
		}
	}
}

// run は、軌道と時計 eph による PPP を行う。reset は、補正の供給元が変わったこと。
func (s *Solver) run(nav navstore.View, sol *solution.Solution, eph config.EphMode, reset bool) error {
	s.resolved = floatOnly
	if len(s.obs) == 0 {
		return spp.ErrNoObservation
	}
	t := s.obs[0].Time
	disp := s.locate(t, nav, sol.Time, eph)

	s.updated.CopyFrom(s.state)
	s.bias.update(t, nav, s.role, eph)
	s.detectChange(nav)
	if eph == s.cfg.Eph {
		reset = false
	}
	s.predictSignals(s.updated, sol, reset)

	for i := range s.obs {
		s.obs[i].excluded = false
	}
	m := measurement{s: s, nav: nav, time: t, disp: disp}
	ok := false
	for iter := 0; iter < maxIter && !ok; iter++ {
		s.work.CopyFrom(s.updated)
		if m.residuals(s.work, prefit); s.kobs.Len() == 0 {
			return errFewSatellites
		}
		if err := s.filter.Update(s.work, &s.kobs); err != nil {
			return fmt.Errorf("measurement update failed: %w", err)
		}
		ok = m.residuals(s.work, postfit)
	}
	if !ok {
		return errResidual
	}
	s.state.CopyFrom(s.work)

	status := solution.PPP
	if res := s.resolve(sol); res > floatOnly && m.residuals(s.work, postfit) {
		s.fixed.CopyFrom(s.work)
		if s.cfg.AR.Cascade || pppar.PositionStd(s.work, keyPos) < pppar.MaxStdFix {
			s.resolved = res
		}
	} else {
		s.nfix = 0
	}
	if s.resolved == fullFix {
		status = solution.Fix
	}
	s.stored = status
	s.finish(nav, sol, status)
	if s.resolved == fullFix && s.hold() {
		s.state.CopyFrom(s.work)
		s.nfix = 0
	}
	if sol.Status == solution.None {
		return errFewSatellites
	}
	return nil
}

// locate は、衛星の位置と姿勢を求め、受信機の潮汐による変位を返す。
func (s *Solver) locate(t gtime.Time, nav navstore.View, solTime gtime.Time, eph config.EphMode) (disp coord.ECEF) {
	list := make([]gnss.Observation, len(s.obs))
	for i := range s.obs {
		list[i] = *s.obs[i].Observation
	}
	s.orbits = ephem.Satellites(s.orbits, t, list, nav, &ephem.Options{Mode: eph, Role: s.role, Antennas: s.tab.Antennas})
	var sun, sunRx coord.ECEF
	if s.cfg.RejEclipse {
		sun, _, _ = model.SunMoon(gtime.GPSToUTC(t), coord.ERP{})
	}
	if s.cfg.Windup != config.WindupOff {
		sunRx, _, _ = model.SunMoon(gtime.GPSToUTC(solTime), coord.ERP{})
	}
	for i := range s.obs {
		o := &s.obs[i]
		o.orbit = s.orbits[i]
		if s.cfg.RejEclipse {
			block := s.tab.Antennas.Block(o.Sat)
			if (block == "" || strings.Contains(block, "BLOCK IIA")) && model.Eclipsed(o.orbit.Pos, sun) {
				o.orbit.Pos = coord.ECEF{}
			}
		}
		if s.cfg.Windup != config.WindupOff {
			o.attitude, o.attOK = model.NominalAttitude(o.orbit.Pos, o.orbit.Vel, sunRx)
		}
	}
	if s.cfg.Tide != config.TideOff {
		var opt model.TideOptions
		if s.tab.ERP != nil {
			opt.ERP = s.tab.ERP.At(gtime.GPSToUTC(t))
		}
		if s.cfg.Tide != config.TideSolid {
			opt.Ocean, opt.Pole = s.tab.Ocean, true
		}
		disp = model.Tide(gtime.GPSToUTC(t), position(s.state), &opt)
	}
	return disp
}

// detectChange は、補正の供給元と位相の不連続の番号が、前回の解から変わった信号を調べる。
func (s *Solver) detectChange(nav navstore.View) {
	for i := range s.obs {
		o := &s.obs[i]
		for f := range s.nfreq {
			g := &o.track.signal[f]
			g.changed = 0
			c, ssr := s.correction(nav, o, f)
			if c == 0 {
				continue
			}
			now := &s.bias.sat[o.Sat][c]
			if !ssr.Time[navstore.SSRCodeBias].IsZero() && g.codeFrom != now.codeSource {
				g.changed |= codeSourceChanged
			}
			if s.cfg.AR.Mode == config.AROff || !s.cfg.AR.Systems.Has(o.Sat.System()) {
				continue
			}
			if g.discont != ssr.Bias[c].Discontinuity {
				g.changed |= discontinuityChanged
			}
			if g.phaseFrom != now.phaseSource {
				g.changed |= phaseSourceChanged
			}
		}
	}
}

var noSSR navstore.SSR

// correction は、信号 f のバイアスを SSR から引くときの信号と、その衛星の SSR を返す。
func (s *Solver) correction(nav navstore.View, o *observation, f int) (gnss.Code, *navstore.SSR) {
	ssr := nav.SSR(s.role, o.Sat)
	if ssr == nil {
		ssr = &noSSR
	}
	return s.bias.ssrCode(ssr.Vendor, o.Sat.System(), o.Signal[f].Code), ssr
}

// resolve は、s.work の位相の整数を決めて拘束する。
func (s *Solver) resolve(sol *solution.Solution) resolution {
	if s.cfg.AR.Mode < config.ARContinuous || s.cfg.Iono != config.IonoEstimate && s.cfg.Iono != config.IonoFree {
		return floatOnly
	}
	s.arSats = s.arSats[:0]
	for i := range s.obs {
		o := &s.obs[i]
		a := pppar.Satellite{Sat: o.Sat, System: o.system, El: o.azel.El, Excluded: o.excluded,
			IGSO3: strings.HasPrefix(s.tab.Antennas.Block(o.Sat), "BEIDOU-3I")}
		for f := range s.nsig {
			a.Valid[f], a.Phase[f] = o.track.signal[f].Valid, o.Signal[f].Phase != 0
			if o.freq[f] != 0 {
				a.Lambda[f] = coord.C / o.freq[f]
			}
			a.Bias[f] = keyBias(o.Sat, f)
		}
		if s.cfg.Iono == config.IonoFree {
			if a.Phase[1] = o.Signal[1].Phase != 0; o.freq[1] != 0 {
				a.Lambda[1] = coord.C / o.freq[1]
			}
			a.Wide, a.WideStd = s.averageWide(o)
		}
		s.arSats = append(s.arSats, a)
	}
	r := s.ar.Resolve(s.arSats, s.work, keyPos)
	sol.Ratio, sol.Threshold = float32(r.Ratio), float32(r.Threshold)
	if s.cfg.AR.Cascade {
		sol.Age = float32(r.Iterations)
	}
	for i := range s.arSats {
		for f := range s.nsig {
			s.obs[i].track.signal[f].Fix = s.arSats[i].Fix[f]
		}
	}
	return [...]resolution{pppar.None: floatOnly, pppar.WideLane: wideLane, pppar.Full: fullFix}[r.Level]
}

// averageWide は、このエポックの Melbourne-Wübbena 結合を平均に加え、平均とその標準偏差(cycle)を
// 返す。この結合は幾何学的な距離と電離層遅延を含まず、ワイドレーンのアンビギュイティだけになる。
// 平均が無ければ、標準偏差を 0 とする。
func (s *Solver) averageWide(o *observation) (mean, std float64) {
	w, g := &o.track.arc.Wide, &o.track.signal
	if (g[0].changed|g[1].changed)&(discontinuityChanged|phaseSourceChanged) != 0 || g[0].Outage > 1 {
		*w = arcs.Mean{}
	}
	l, p := s.correct(o, o.azel, s.satelliteDelay(o, position(s.work)), s.receiverDelay(o.azel), o.track.windup)
	if l[0] != 0 && l[1] != 0 && p[0] != 0 && p[1] != 0 {
		f1, f2 := o.freq[0], o.freq[1]
		v := (l[0]*f1-l[1]*f2)/coord.C - (f1-f2)/(f1+f2)*(p[0]*f1+p[1]*f2)/coord.C
		w.Add(o.Time, v, o.azel.El)
	}
	return w.Value, w.Std()
}

// finish は、解と衛星ごとの状態を更新する。
func (s *Solver) finish(nav navstore.View, sol *solution.Solution, status solution.Status) {
	sol.NumSat = 0
	for i := range s.obs {
		o := &s.obs[i]
		for f := range s.nfreq {
			g := &o.track.signal[f]
			if g.Valid {
				g.Lock++
				g.Outage = 0
				if f == 0 {
					sol.NumSat++
					s.extend(o)
				}
			}
			g.SNR = o.Signal[f].SNR
			c, ssr := s.correction(nav, o, f)
			g.discont, g.phaseFrom, g.codeFrom = 0, 0, 0
			if c != 0 {
				b := &s.bias.sat[o.Sat][c]
				g.discont, g.phaseFrom, g.codeFrom = ssr.Bias[c].Discontinuity, b.phaseSource, b.codeSource
			}
			if g.Slip&3 != 0 {
				g.NumSlip++
			}
			if g.Fix == 2 && status != solution.Fix {
				g.Fix = 1
			}
		}
	}
	if sol.Status = status; sol.NumSat < minSats {
		sol.Status = solution.None
	}
	x := s.state
	if s.resolved > floatOnly {
		x = s.fixed
	}
	sol.Pos = position(x)
	at := func(i, j kf.Key) float32 { return float32(x.Cov(keyPos+i, keyPos+j)) }
	sol.PosCov = solution.Cov{at(0, 0), at(1, 1), at(2, 2), at(1, 0), at(1, 2), at(2, 0)}
	for i := range sol.ClockBias {
		k := keyClock + kf.Key(i)
		sol.ClockBias[i] = 0
		if x.Var(k) < clockVar {
			v := x.X(k)
			if i > 0 {
				v -= x.X(keyClock)
			}
			sol.ClockBias[i] = v / coord.C
		}
	}
}

// extend は、衛星 o のいまの弧に、このエポックを加える。
func (s *Solver) extend(o *observation) {
	a := &o.track.arc
	a.Duration += math.Abs(s.tt)
	if a.Group = int(o.system); !s.cfg.AR.Systems.Has(o.Sat.System()) || o.system == gnss.GLONASS {
		a.Group = -1
	}
	for f := range a.Lambda {
		if a.Lambda[f] = 0; o.freq[f] != 0 {
			a.Lambda[f] = coord.C / o.freq[f]
		}
	}
}

// end は、衛星 sat の弧を終わらせて、位相バイアスを x から除く。区間全体の整数を決めるなら、残しておく。
// 補正を替えて同じエポックを解き直すことがあるので、弧の値は、エポックを処理する前のものを使う。
func (s *Solver) end(x *kf.State, sat gnss.Sat, f int) {
	k, t := keyBias(sat, f), &s.tracks[sat]
	if s.arcs == nil || x.X(k) == 0 {
		x.Drop(k)
		return
	}
	s.arcs.End(x, k, t.before)
	t.arc.Duration = 0
}

// ResolveSession は、これまでの全エポックの整数を1組に決めて、sol の位置を解き直す。
func (s *Solver) ResolveSession(sol *solution.Solution) (arcs.Result, bool) {
	var now []arcs.Active
	for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
		now = append(now, arcs.Active{Arc: s.tracks[i].arc, Bias: keyBias(i, 0)})
	}
	return s.arcs.Resolve(s.state, keyPos, now, sol)
}

// hold は、同じ衛星の組で整数が続けて決まり、実数の解を置き換えてよいかどうかを返す。
func (s *Solver) hold() bool {
	if s.cfg.AR.Mode != config.ARFixHold {
		return false
	}
	var list []gnss.Sat
	for i := range s.obs {
		if g := &s.obs[i].track.signal; g[0].Fix == 2 || g[1].Fix == 2 {
			list = append(list, s.obs[i].Sat)
		}
	}
	added := false
	for _, a := range list {
		for _, b := range list {
			if p := &s.tracks[a].holding[b]; !*p {
				*p, added = true, true
			}
		}
	}
	if added {
		s.nfix = 0
		return false
	}
	s.nfix++
	return float64(s.nfix) >= math.Floor(float64(s.cfg.AR.MinFix)/math.Abs(s.tt)+0.5)
}
