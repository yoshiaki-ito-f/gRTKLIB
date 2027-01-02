package rtk

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// Satellites は、移動局がこのエポックで観測した衛星の状態を dst に加える。
func (s *Solver) Satellites(dst []solution.SatStatus) []solution.SatStatus {
	all := make([]solution.SignalStatus, 0, len(s.obs[rover])*s.nsig)
	for i := range s.obs[rover] {
		sat := s.obs[rover][i].Sat
		t, n := &s.tracks[sat], len(all)
		for f := range s.nsig {
			all = append(all, t.signal[f].SignalStatus)
		}
		dst = append(dst, solution.SatStatus{Sat: sat, Used: t.used, AzEl: t.azel, Signals: all[n:len(all):len(all)]})
	}
	return dst
}

// Stat は、このエポックの推定値を返す。Y は、整数を最後に決めたときの値。
func (s *Solver) Stat(sol *solution.Solution) *solution.Stat {
	estimate := func(k kf.Key) solution.Estimate { return solution.Estimate{X: s.state.X(k), Y: s.fixed.X(k)} }
	st := &solution.Stat{Time: sol.Time, Status: sol.Status}
	for i := range st.Pos {
		st.Pos[i] = estimate(keyPos + kf.Key(i))
	}
	pos := sol.Pos.Geodetic()
	st.Motion = &solution.Motion{Vel: pos.ToENU(sol.Vel)}
	if s.cfg.Dynamics == config.Accel {
		motion := func(x *kf.State) solution.Motion {
			return solution.Motion{Vel: pos.ToENU(vector(x, keyPos+3)), Acc: pos.ToENU(vector(x, keyPos+6))}
		}
		*st.Motion, st.MotionFixed = motion(s.state), motion(s.fixed)
	}
	for i := range st.Clock {
		st.Clock[i] = sol.ClockBias[i] * 1e9
	}
	if s.cfg.Iono == config.IonoEstimate {
		for i := range s.obs[rover] {
			sat := s.obs[rover][i].Sat
			if t := &s.tracks[sat]; t.used {
				st.Iono = append(st.Iono, solution.IonoStat{Sat: sat, AzEl: t.azel, Delay: estimate(keyIonosphere(sat))})
			}
		}
	}
	if s.cfg.Trop.Estimated() {
		st.Trop = []solution.Estimate{estimate(keyTroposphere(rover)), estimate(keyTroposphere(base))}
	}
	return st
}
