// Package rtk は、基準局との二重差による相対測位(DGPS、RTK、スタティック、移動基線)を行う。
package rtk

import (
	"errors"
	"fmt"
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/arcs"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/spp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

const (
	maxFreq = 5
	minSats = 4 // 解とみなす衛星の数の下限

	posVar   = 30.0 * 30.0 // 状態の初期分散(m²)
	velVar   = 10.0 * 10.0
	accVar   = 10.0 * 10.0
	gradVar  = 0.001 * 0.001
	fixedVar = 1e-8
	tiny     = 1e-6 // 0 とみなされないための、状態の初期値
	wetDelay = 0.15 // 天頂の湿潤遅延の初期値(m)

	ionoGap = 120 // 電離層の状態を捨てるまでのエポック数

	// maxBaseSkew は、移動基線で、移動局と基準局の時刻の差の上限(s)。
	maxBaseSkew = 1 + 2*gtime.Tolerance
)

// 解けない理由。
var (
	ErrNoBase     = errors.New("no base station observations")
	errBasePos    = errors.New("no base station position")
	errAge        = errors.New("base station observations are too old")
	errNoCommon   = errors.New("no common satellites between rover and base station")
	errNoPosition = errors.New("no initial rover position")
	errFew        = errors.New("not enough satellites for double differences")
)

// Check は、相対測位では解けない設定を調べる。
func Check(cfg *config.Config) error {
	if cfg.Iono == config.IonoFree && cfg.NumFreq < 2 {
		return errors.New("relative positioning with pos1-ionoopt=dual-freq (ionosphere-free combination) needs two or more frequencies; set pos1-frequency to l1+2 or more")
	}
	return nil
}

// Station は、移動局か基準局のデータ。Receiver と Ocean は nil でよい。
type Station struct {
	Pos      coord.ECEF     // 位置。移動基線では使わない。ローバーでは fixed でだけ使う
	Receiver *model.Antenna // nil なら位相特性を補正しない
	Delta    coord.ENU      // アンテナの偏心(m)
	Ocean    *model.OceanLoading
}

// Tables は、処理の間に変わらないデータ。
type Tables struct {
	spp.Tables
	ERP         *model.EarthRotation
	Rover, Base Station
}

const (
	rover = iota
	base
)

// signalTrack は、1つの信号の、エポックをまたいで持つ値。
type signalTrack struct {
	solution.SignalStatus
	gf   float64       // 前回の、第1周波数との線形結合(m)
	half bool          // 両局とも半サイクルの不定が無い
	lli  [2]gnss.LLI   // 局ごとの、前回の受信機の知らせ
	seen [2]gtime.Time // 局ごとの、前回の位相の時刻
}

// track は、1つの衛星の、エポックをまたいで持つ値。
type track struct {
	used      bool       // 単独測位に使った
	azel      coord.AzEl // 単独測位の位置から見た方向
	signal    [maxFreq]signalTrack
	reflected bool     // 反射波とみなして使わない
	score     float64  // ならした判定(0〜1)
	arc       arcs.Arc // いまの弧。区間全体の整数を決めるときだけ使う
}

// observation は、1つの局の1機の衛星の観測と、計算の途中の値。
type observation struct {
	gnss.Observation
	freq     [maxFreq]float64
	antIndex [maxFreq]int
	orbit    ephem.State
	los      coord.ECEF
	azel     coord.AzEl
	res      [2 * maxFreq]float64 // 幾何学的距離との差(m)。位相、擬似距離の順。無ければ 0
}

// pair は、両局が観測した衛星。
type pair struct {
	sat         gnss.Sat
	group       int
	track       *track
	rover, base *observation
}

// Solver は、相対測位の状態を持つ。並行に使ってはならない。
type Solver struct {
	cfg   *config.Config
	tab   *Tables
	sites [2]Station
	sel   *gnss.Selection
	base  *spp.Solver // 移動基線の基準局の単独測位
	nfreq int         // 観測の周波数の数
	nsig  int         // 状態を持つ周波数の数。電離層フリー結合では 1
	amb   bool        // 搬送波位相を使う
	ref   coord.ECEF  // 基準局の位置

	state *kf.State // 実数の解
	fixed *kf.State // 最後に整数を決めた解
	work  *kf.State
	prev  *kf.State

	filter kf.Filter
	dd     differences

	tracks [gnss.MaxSat + 1]track
	obs    [2][]observation
	held   [2][]observation // 補間に使う、基準局の最近の2つのエポック。新しい順
	pairs  []pair
	orbits []ephem.State
	list   []gnss.Observation
	disp   [2]coord.ECEF // 潮汐による変位
	tt     float64       // 前回からの時間(s)
	age    float64       // 基準局の観測との時刻の差(s)
	time   gtime.Time    // 解の時刻
	arcs   *arcs.Store   // 区間全体の整数を決めないなら nil
	nfix   int           // 続けて整数が決まった回数
}

// New は Solver を作る。
func New(cfg *config.Config, tab *Tables) *Solver {
	s := &Solver{cfg: cfg, tab: tab, sites: [2]Station{tab.Rover, tab.Base}, sel: cfg.Selection(),
		base: spp.New(cfg, tab.Tables), nfreq: min(cfg.NumFreq, maxFreq), amb: cfg.Mode != config.DGPS, ref: tab.Base.Pos}
	for i := range s.sites {
		if s.sites[i].Receiver == nil {
			s.sites[i].Receiver = new(model.Antenna)
		}
	}
	s.filter.Stable = true
	s.nsig = s.nfreq
	if cfg.Iono == config.IonoFree {
		s.nsig = 1
	}
	size := numKeys
	if cfg.AR.Session {
		size += arcs.MaxStored
		s.arcs = arcs.NewStore(kf.Key(numKeys))
	}
	for _, p := range []**kf.State{&s.state, &s.fixed, &s.work, &s.prev} {
		*p = kf.NewState(size)
	}
	return s
}

// Base は、直前のエポックでの基準局の位置を返す。
func (s *Solver) Base() coord.ECEF { return s.ref }

// SetBase は、次のエポックから使う基準局の位置を変える。受信中に位置が分かるときに使う。
func (s *Solver) SetBase(pos coord.ECEF) { s.ref = pos }

func square(x float64) float64 { return x * x }

// Solve は1エポックを処理する。sats と sol は、移動局の単独測位の結果で、解ければ sol を相対測位の
// 解で上書きする。tt は前回からの時間(s)。解けなければ、理由を返す。
func (s *Solver) Solve(obs, ref []gnss.Observation, sats []spp.Satellite, nav navstore.View, sol *solution.Solution, tt float64) error {
	s.tt, s.time = tt, sol.Time
	s.prepare(obs, sats)
	if len(obs) == 0 {
		return spp.ErrNoObservation
	}
	if len(ref) == 0 {
		return ErrNoBase
	}
	if s.cfg.Mode == config.MovingBase {
		if err := s.locateBase(ref, nav, sol); err != nil {
			sol.Status = solution.None
			return err
		}
	} else {
		sol.Age = float32(obs[0].Time.Sub(ref[0].Time))
		if math.Abs(float64(sol.Age)) > s.cfg.MaxAge {
			return errAge
		}
	}
	if s.ref.Norm() <= 0 {
		return errBasePos
	}
	s.age = obs[0].Time.Sub(ref[0].Time)
	s.locate(obs, ref, nav)
	s.undifference(base, s.ref, s.obs[base])
	if s.cfg.InterpBase {
		s.interpolate(ref, nav)
	}
	if s.match(); len(s.pairs) == 0 {
		return errNoCommon
	}
	s.predict(sol)
	err := s.estimate(sol)
	if err != nil {
		s.nfix = 0
	}
	s.finish(err == nil && sol.Status == solution.Fix)
	return err
}

// prepare は、衛星の状態に単独測位の結果を入れる。
func (s *Solver) prepare(obs []gnss.Observation, sats []spp.Satellite) {
	for i := range s.tracks {
		t := &s.tracks[i]
		t.used, t.azel = false, coord.AzEl{}
		for f := range s.nfreq {
			g := &t.signal[f]
			g.Valid, g.SNR, g.Slip, g.Fix, g.CodeRes, g.PhaseRes = false, 0, 0, 0, 0, 0
		}
	}
	for i := range sats {
		t := &s.tracks[obs[i].Sat]
		t.used, t.azel = sats[i].Used, sats[i].AzEl
		if t.used {
			t.signal[0].CodeRes = sats[i].Residual
		}
		t.signal[0].SNR = obs[i].Signal[0].SNR
	}
	s.obs[rover] = s.load(s.obs[rover], obs)
	s.pairs = s.pairs[:0]
}

// locateBase は、移動基線の基準局の、移動局の時刻での位置を求める。
func (s *Solver) locateBase(ref []gnss.Observation, nav navstore.View, sol *solution.Solution) error {
	var b solution.Solution
	if _, err := s.base.Solve(ref, nav, &b); err != nil {
		return fmt.Errorf("single positioning of the base station failed: %w", err)
	}
	sol.Age = float32(sol.Time.Sub(b.Time))
	if math.Abs(float64(sol.Age)) > maxBaseSkew {
		return errAge
	}
	for i := range s.ref {
		s.ref[i] = b.Pos[i] + b.Vel[i]*float64(sol.Age)
	}
	return nil
}

func (s *Solver) load(dst []observation, obs []gnss.Observation) []observation {
	dst = dst[:0]
	for i := range obs {
		dst = append(dst, observation{Observation: obs[i]})
	}
	return dst
}

// locate は、衛星の位置と信号の周波数、受信機の潮汐による変位を求める。
func (s *Solver) locate(obs, ref []gnss.Observation, nav navstore.View) {
	s.obs[base] = s.load(s.obs[base], ref)
	t := obs[0].Time
	s.orbit(t, nav, s.obs[rover], obs)
	s.orbit(t, nav, s.obs[base], ref)

	s.disp[base] = s.tide(base, s.ref)
}

// tide は、位置 r にある局 site の、潮汐による変位を返す。
func (s *Solver) tide(site int, r coord.ECEF) coord.ECEF {
	if s.cfg.Tide == config.TideOff {
		return coord.ECEF{}
	}
	utc := gtime.GPSToUTC(s.obs[rover][0].Time)
	var opt model.TideOptions
	if s.tab.ERP != nil {
		opt.ERP = s.tab.ERP.At(utc)
	}
	if s.cfg.Tide != config.TideSolid {
		opt.Ocean, opt.Pole = s.sites[site].Ocean, true
	}
	return model.Tide(utc, r, &opt)
}

// orbit は、時刻 t に届いた信号の、衛星の位置と信号の周波数を dst に入れる。
func (s *Solver) orbit(t gtime.Time, nav navstore.View, dst []observation, obs []gnss.Observation) {
	s.orbits = ephem.Satellites(s.orbits, t, obs, nav, &ephem.Options{Mode: s.cfg.Eph, Antennas: s.tab.Antennas})
	for i := range dst {
		o := &dst[i]
		o.orbit = s.orbits[i]
		sys := o.Sat.System()
		fcn, known := nav.GLOChannel(o.Sat)
		for f := range s.nfreq {
			c := o.Signal[f].Code
			o.freq[f], o.antIndex[f] = 0, -1
			if c == 0 || sys == gnss.GLONASS && !known {
				continue
			}
			o.freq[f] = gnss.Frequency(sys, c, fcn)
			o.antIndex[f] = gnss.AntennaIndex(sys, gnss.BandIndex(sys, c.Band()))
		}
	}
}

// group は、二重差を作る衛星系の組の番号を返す。無ければ -1。
func group(sys gnss.System) int {
	switch sys {
	case gnss.GPS, gnss.SBAS:
		return 0
	case gnss.GLONASS:
		return 1
	case gnss.Galileo:
		return 2
	case gnss.BeiDou, gnss.BeiDou2:
		return 3
	case gnss.QZSS:
		return 4
	case gnss.NavIC:
		return 5
	}
	return -1
}

const numGroups = 6

// match は、両局が観測し、基準局での仰角が足りる衛星を選ぶ。
func (s *Solver) match() {
	a, b := s.obs[rover], s.obs[base]
	for i, j := 0, 0; i < len(a) && j < len(b); {
		switch {
		case a[i].Sat < b[j].Sat:
			i++
		case a[i].Sat > b[j].Sat:
			j++
		default:
			if g := group(a[i].Sat.System()); g >= 0 && b[j].azel.El >= s.cfg.ElMask {
				s.pairs = append(s.pairs, pair{sat: a[i].Sat, group: g, track: &s.tracks[a[i].Sat], rover: &a[i], base: &b[j]})
			}
			i++
			j++
		}
	}
}

// estimate は、観測更新をして整数を決め、sol に解を入れる。
func (s *Solver) estimate(sol *solution.Solution) error {
	s.work.CopyFrom(s.state)
	if position(s.work).Norm() <= 0 {
		return errNoPosition
	}
	s.disp[rover] = s.tide(rover, position(s.work))

	n := s.cfg.NumIter
	if s.cfg.Mode == config.MovingBase && s.cfg.BaseLen > 0 {
		n += 2
	}
	posterior := 0.0 // 位置の分散の平均(m²)
	for i := range n {
		s.undifference(rover, position(s.work), s.obs[rover])
		if i == 0 && s.cfg.NLOS {
			s.findReflected()
		}
		if s.difference(s.work, posterior); s.dd.obs.Len() == 0 {
			return errFew
		}
		if i > 0 { // 線形化の点だけを替え、更新前の共分散からやり直す
			s.prev.CopyFrom(s.work)
			s.work.CopyFrom(s.state)
			for _, k := range s.work.Keys() {
				s.work.Set(k, s.prev.X(k))
			}
		}
		if err := s.filter.UpdateCov(s.work, &s.dd.obs, s.dd.covariance()); err != nil {
			return fmt.Errorf("measurement update failed: %w", err)
		}
		posterior = (s.work.Var(keyPos) + s.work.Var(keyPos+1) + s.work.Var(keyPos+2)) / 3
	}
	s.undifference(rover, position(s.work), s.obs[rover])
	s.difference(s.work, posterior)
	s.state.CopyFrom(s.work)

	ns := 0
	for i := range s.pairs {
		for f := range s.nsig {
			if g := &s.pairs[i].track.signal[f]; g.Valid {
				g.Lock++
				g.Outage = 0
				if f == 0 {
					ns++
					s.extend(&s.pairs[i])
				}
			}
		}
	}
	if ns < minSats {
		return errFew
	}
	x, status := s.state, solution.Float
	if !s.amb {
		status = solution.DGPS
	}
	if s.resolve(sol) > 1 {
		s.undifference(rover, position(s.fixed), s.obs[rover])
		s.difference(s.fixed, 0)
		if s.nfix++; s.nfix >= s.cfg.AR.MinFix && s.cfg.AR.Mode == config.ARFixHold {
			s.hold()
		}
		x, status = s.fixed, solution.Fix
	} else {
		s.nfix = 0
	}

	sol.Status, sol.NumSat = status, ns
	sol.Pos, sol.PosCov = position(x), covariance(x, keyPos)
	if s.cfg.Dynamics == config.Accel {
		sol.Vel, sol.VelCov = vector(x, keyPos+3), covariance(x, keyPos+3)
	}
	return nil
}

func covariance(x *kf.State, k kf.Key) solution.Cov {
	at := func(i, j kf.Key) float32 { return float32(x.Cov(k+i, k+j)) }
	return solution.Cov{at(0, 0), at(1, 1), at(2, 2), at(1, 0), at(1, 2), at(2, 0)}
}

// finish は、次のエポックのために、位相の時刻などを残す。
func (s *Solver) finish(fix bool) {
	for site := range s.obs {
		for i := range s.obs[site] {
			o := &s.obs[site][i]
			for f := range s.nfreq {
				if o.Signal[f].Phase != 0 {
					s.tracks[o.Sat].signal[f].seen[site] = o.Time
				}
			}
		}
	}
	for i := range s.pairs {
		p := &s.pairs[i]
		for f := range s.nsig {
			g := &p.track.signal[f]
			g.SNR = p.rover.Signal[f].SNR
			if g.Fix == 2 && !fix {
				g.Fix = 1
			}
			if g.Slip&gnss.LLISlip != 0 {
				g.NumSlip++
			}
		}
	}
}

// baseline は、位置 r までの基線の長さ(m)を返す。
func (s *Solver) baseline(r coord.ECEF) float64 {
	d := [3]float64{r[0] - s.ref[0], r[1] - s.ref[1], r[2] - s.ref[2]}
	return mat.Norm(d[:])
}
