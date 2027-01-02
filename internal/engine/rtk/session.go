package rtk

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/arcs"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// extend は、衛星の組 p のいまの弧に、このエポックを加える。
func (s *Solver) extend(p *pair) {
	if s.arcs == nil {
		return
	}
	a := &p.track.arc
	a.Duration += math.Abs(s.tt)
	f1, f2 := p.rover.freq[0], p.rover.freq[1]
	if a.Group = p.group; p.group == group(gnss.GLONASS) || p.group == group(gnss.BeiDou) && !s.cfg.AR.BeiDou ||
		f1 == 0 || f2 == 0 || f1 != p.base.freq[0] || f2 != p.base.freq[1] {
		a.Group = -1
		return
	}
	a.Lambda = [2]float64{coord.C / f1, coord.C / f2}
	var phase, code [2]float64 // 両局の差
	for f := range phase {
		x, y := &p.rover.Signal[f], &p.base.Signal[f]
		if phase[f], code[f] = single(x.Phase, y.Phase), single(x.Range, y.Range); phase[f] == 0 || code[f] == 0 {
			return
		}
	}
	a.Wide.Add(p.rover.Time, phase[0]-phase[1]-(f1-f2)/(f1+f2)*(code[0]*f1+code[1]*f2)/coord.C, p.rover.azel.El)
}

// end は、衛星 sat の弧を終わらせて、位相バイアスを除く。区間全体の整数を決めるなら、残しておく。
func (s *Solver) end(sat gnss.Sat, f int) {
	k := keyBias(sat, f)
	if s.arcs == nil {
		s.state.Drop(k)
		return
	}
	s.arcs.End(s.state, k, s.tracks[sat].arc)
	s.tracks[sat].arc = arcs.Arc{}
}

// ResolveSession は、これまでの全エポックの整数を1組に決めて、sol の位置を解き直す。
func (s *Solver) ResolveSession(sol *solution.Solution) (arcs.Result, bool) {
	var now []arcs.Active
	for i := gnss.Sat(1); i <= gnss.MaxSat; i++ {
		now = append(now, arcs.Active{Arc: s.tracks[i].arc, Bias: keyBias(i, 0)})
	}
	return s.arcs.Resolve(s.state, keyPos, now, sol)
}
