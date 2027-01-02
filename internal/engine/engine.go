// Package engine は、1エポックの観測と補正から測位解を求める。時計、ファイル、通信には
// 触れないので、後処理とリアルタイム処理が同じ計算を使う。
package engine

import (
	"errors"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/arcs"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/ppp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/rtk"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/spp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// Epoch は、1つの時刻の観測。衛星の番号順に並べる。
type Epoch struct {
	Rover, Base []gnss.Observation
}

// Reference は、処理の間に変わらないデータ。
type Reference struct {
	ppp.Tables
	Base     rtk.Station // 基準局
	RoverPos coord.ECEF  // fixed での、ローバーの位置
}

// Result は、1エポックの結果。
type Result struct {
	Solution solution.Solution
	Base     coord.ECEF           // 基準局の位置
	Sats     []solution.SatStatus // 観測した衛星。番号順
	Stat     *solution.Stat       // 解が無ければ nil
	Reason   error                // 解が無い理由
}

// Clone は、次の Process で変わらない写しを返す。
func (r *Result) Clone() *Result {
	c := *r
	c.Sats = slices.Clone(r.Sats)
	for i := range c.Sats {
		c.Sats[i].Signals = slices.Clone(c.Sats[i].Signals)
	}
	if r.Stat != nil {
		s := *r.Stat
		s.Trop, s.Iono = slices.Clone(s.Trop), slices.Clone(s.Iono)
		c.Stat = &s
	}
	return &c
}

// Session は、エポックをまたぐ状態を持つ測位処理。並行に使ってはならない。
type Session struct {
	cfg    *config.Config
	ref    *Reference
	single *spp.Solver
	ppp    *ppp.Solver // PPP でなければ nil
	rtk    *rtk.Solver // 相対測位でなければ nil

	rover  []gnss.Observation
	result Result
	stat   solution.Stat
	motion solution.Motion
	signal []solution.SignalStatus

	interval float64 // 前のエポックからの時間(s)
}

// NewSession は測位処理を始める。cfg と ref は、使っている間に変えてはならない。
func NewSession(cfg *config.Config, ref *Reference) (*Session, error) {
	if err := checkSession(cfg); err != nil {
		return nil, err
	}
	s := &Session{cfg: cfg, ref: ref, single: spp.New(cfg, ref.Tables.Tables)}
	switch {
	case cfg.Mode == config.Single:
	case cfg.Mode.PPP():
		if err := ppp.Check(cfg); err != nil {
			return nil, err
		}
		s.ppp = ppp.New(cfg, &ref.Tables)
	default:
		if err := rtk.Check(cfg); err != nil {
			return nil, err
		}
		t := &ref.Tables
		s.rtk = rtk.New(cfg, &rtk.Tables{Tables: t.Tables, ERP: t.ERP, Base: ref.Base,
			Rover: rtk.Station{Pos: ref.RoverPos, Receiver: t.Receiver, Delta: t.Delta, Ocean: t.Ocean}})
	}
	return s, nil
}

// checkSession は、区間全体の整数を決められない設定を調べる。
func checkSession(cfg *config.Config) error {
	switch {
	case !cfg.AR.Session:
		return nil
	case cfg.Mode != config.Static && cfg.Mode != config.PPPStatic:
		return errors.New("pos2-arsession=on needs pos1-posmode to be static or ppp-static")
	case cfg.Iono != config.IonoFree:
		return errors.New("pos2-arsession=on needs pos1-ionoopt=dual-freq (ionosphere-free combination)")
	case cfg.AR.Mode != config.ARContinuous && cfg.AR.Mode != config.ARFixHold:
		return errors.New("pos2-arsession=on needs pos2-armode to be continuous or fix-and-hold")
	case cfg.Direction == config.Combined:
		return errors.New("pos2-arsession=on cannot be used with pos1-soltype=combined; use forward or backward")
	}
	return nil
}

// ResolveSession は、pos2-arsession=on のとき、これまでの全エポックの整数を1組に決めて、sol の位置を
// 解き直す。決まらなければ、sol を変えずに false を返す。
func (s *Session) ResolveSession(sol *solution.Solution) (arcs.Result, bool) {
	if s.rtk != nil {
		return s.rtk.ResolveSession(sol)
	}
	return s.ppp.ResolveSession(sol)
}

// PPP は、PPP の計算を返す。PPP のモードでなければ nil。
func (s *Session) PPP() *ppp.Solver { return s.ppp }

// SetBase は、次のエポックから使う基準局の位置を変える。相対測位でなければ何もしない。
func (s *Session) SetBase(pos coord.ECEF) {
	if s.rtk != nil {
		s.rtk.SetBase(pos)
	}
}

// Process は1エポックを処理する。返す結果は、次の Process で上書きされる。
func (s *Session) Process(ep Epoch, nav navstore.View) *Result {
	s.rover = append(s.rover[:0], ep.Rover...)
	for i := range s.rover {
		o := &s.rover[i]
		block := s.ref.Antennas.Block(o.Sat)
		selectSignals(o, picks(o.Sat.SystemOf(block), block, &s.cfg.Signals))
	}
	r := &s.result
	last := r.Solution.Time
	sats, err := s.single.Solve(s.rover, nav, &r.Solution)
	r.Reason, r.Stat = err, nil
	if s.cfg.Mode != config.Single {
		s.precise(ep, sats, nav, last)
		return r
	}
	s.satellites(sats)
	if err == nil {
		s.stat = s.singleStat(&r.Solution)
		r.Stat = &s.stat
	}
	return r
}

// precise は、単独測位の結果から、PPP か相対測位の解を求める。last は前のエポックの時刻。
func (s *Session) precise(ep Epoch, sats []spp.Satellite, nav navstore.View, last gtime.Time) {
	r := &s.result
	r.Sats = r.Sats[:0]
	if len(sats) == 0 || r.Reason != nil && s.cfg.Dynamics == config.NoDynamics {
		return
	}
	if !last.IsZero() {
		s.interval = r.Solution.Time.Sub(last)
	}
	if !s.cfg.Output.Single {
		r.Solution.Status = solution.None
	}
	var solver interface {
		Satellites([]solution.SatStatus) []solution.SatStatus
		Stat(*solution.Solution) *solution.Stat
	}
	var err error
	if s.rtk != nil { // 信号は、PPP のための選択をする前のものを使う
		err = s.rtk.Solve(ep.Rover, ep.Base, sats, nav, &r.Solution, s.interval)
		r.Base, solver = s.rtk.Base(), s.rtk
	} else {
		err = s.ppp.Solve(s.rover, sats, nav, &r.Solution, s.interval)
		solver = s.ppp
	}
	r.Sats = solver.Satellites(r.Sats)
	if r.Solution.Status == solution.None {
		r.Reason = err
		return
	}
	r.Reason, r.Stat = nil, solver.Stat(&r.Solution)
}

// satellites は、単独測位での衛星の状態を結果に入れる。
func (s *Session) satellites(sats []spp.Satellite) {
	r := &s.result
	r.Sats, s.signal = r.Sats[:0], s.signal[:0]
	if cap(s.signal) < len(sats) {
		s.signal = make([]solution.SignalStatus, 0, len(sats))
	}
	for i := range sats {
		st := solution.SignalStatus{SNR: s.rover[i].Signal[0].SNR}
		if sats[i].Used {
			st.CodeRes = sats[i].Residual
		}
		s.signal = append(s.signal, st)
		r.Sats = append(r.Sats, solution.SatStatus{Sat: s.rover[i].Sat, Used: sats[i].Used, AzEl: sats[i].AzEl,
			Signals: s.signal[i : i+1 : i+1]})
	}
}

func (s *Session) singleStat(sol *solution.Solution) solution.Stat {
	st := solution.Stat{Time: sol.Time, Status: sol.Status, Motion: &s.motion}
	for i := range st.Pos {
		st.Pos[i].X = sol.Pos[i]
	}
	s.motion = solution.Motion{Vel: sol.Pos.Geodetic().ToENU(sol.Vel)}
	for i := range st.Clock {
		st.Clock[i] = sol.ClockBias[i] * 1e9
	}
	return st
}
