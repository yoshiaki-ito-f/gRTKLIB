package postproc

import (
	"fmt"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/ppp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// epochTolerance は、同じエポックとみなす時刻の差(s)。
const epochTolerance = 0.005

// epoch は、1つの受信機の、ある時刻の観測。使わない衛星は除いてある。
type epoch struct {
	time gtime.Time
	obs  []gnss.Observation
}

// epochs は、受信機 rcv の観測を、時刻ごとにまとめる。
func (j *Job) epochs(obs []gnss.Observation, rcv gnss.Receiver) (list []epoch) {
	use := func(o *gnss.Observation) bool {
		return j.Config.Systems.Has(o.Sat.System()) && j.Config.ExclSats[o.Sat] != gnss.Exclude
	}
	for i := 0; i < len(obs); {
		if obs[i].Rcv != rcv {
			i++
			continue
		}
		e := epoch{time: obs[i].Time}
		first, all := i, true
		for ; i < len(obs) && obs[i].Rcv == rcv && obs[i].Time.Sub(e.time) <= epochTolerance; i++ {
			all = all && use(&obs[i])
		}
		if e.obs = obs[first:i:i]; !all {
			e.obs = slices.DeleteFunc(slices.Clone(e.obs), func(o gnss.Observation) bool { return !use(&o) })
		}
		list = append(list, e)
	}
	return list
}

// baseMatcher は、移動局のエポックごとに、組にする基準局のエポックを選ぶ。エポックは処理する順に並べる。
type baseMatcher struct {
	epochs []epoch
	next   int
	sign   float64 // 後ろ向きなら -1
	interp bool    // 移動局の時刻の先のエポックを使い、その前のエポックとの間を補間する
}

func (m *baseMatcher) match(t gtime.Time) []gnss.Observation {
	ahead := func(i int) float64 { return m.sign * m.epochs[i].time.Sub(t) }
	if m.interp {
		for m.next < len(m.epochs) && ahead(m.next) <= -gtime.Tolerance {
			m.next++
		}
	} else {
		for m.next+1 < len(m.epochs) && ahead(m.next+1) <= gtime.Tolerance {
			m.next++
		}
	}
	if m.next >= len(m.epochs) {
		return nil
	}
	return m.epochs[m.next].obs
}

// located は、解と、そのときの基準局の位置。
type located struct {
	solution.Solution
	base coord.ECEF
}

// process は、エポックごとに測位して解を書く。
func (j *Job) process(d *data, out *output) error {
	c := j.Config
	if _, err := out.sol.Write(out.w.AppendHeader(nil)); err != nil {
		return err
	}
	out.nfreq = 1
	if c.Mode != config.Single && c.Iono != config.IonoFree {
		out.nfreq = c.NumFreq
	}
	var write func(*located) error = func(s *located) error {
		out.buf = out.w.AppendSolution(out.buf[:0], &s.Solution, s.base)
		_, err := out.sol.Write(out.buf)
		return err
	}
	var last *lastSolution
	if c.Output.StaticSingle && (c.Mode == config.PPPStatic || c.Mode == config.Static) {
		last = new(lastSolution)
		write = func(s *located) error { last.add(s); return nil }
	}

	rover, base := j.epochs(d.obs, gnss.Rover), j.epochs(d.obs, gnss.Rover+1)
	direction := c.Direction
	if c.Mode == config.Single { // 前のエポックに影響されないので、向きによらない
		direction = config.Forward
	}
	var err error
	if direction == config.Combined {
		var list [2][]located
		for i := range list {
			keep := func(s *located) error { list[i] = append(list[i], *s); return nil }
			if err := j.pass(d, out, rover, base, i == 1, i == 1, keep); err != nil {
				return err
			}
		}
		slices.Reverse(list[1])
		err = combine(c, list[0], list[1], write)
	} else {
		err = j.pass(d, out, rover, base, direction == config.Backward, true, write)
	}
	if err == nil && last != nil && last.Status != solution.None {
		out.buf = out.w.AppendSolution(out.buf[:0], &last.Solution, last.base)
		_, err = out.sol.Write(out.buf)
	}
	return err
}

// pass は、全エポックを1つの向きに処理し、解があれば emit に渡す。final は、PPP の状態を記録すること。
func (j *Job) pass(d *data, out *output, rover, base []epoch, backward, final bool, emit func(*located) error) error {
	s, err := engine.NewSession(j.Config, &d.Ref)
	if err != nil {
		return err
	}
	m := baseMatcher{epochs: base, sign: 1, interp: j.Config.InterpBase}
	if backward {
		rover, m.epochs, m.sign = slices.Clone(rover), slices.Clone(base), -1
		slices.Reverse(rover)
		slices.Reverse(m.epochs)
	}
	var rec *ppp.Recorder
	if final && out.kf != nil {
		rec = s.PPP().Recorder(j.FilterLevel)
		if _, err := out.kf.Write(rec.AppendHeader(nil)); err != nil {
			return err
		}
	}
	var held *located // 区間全体の整数を決めるときに、解き直すまで書かずに置く最後の解
	write := emit
	if j.Config.AR.Session {
		emit = func(l *located) error {
			last := held
			held = &located{l.Solution, l.base}
			if last == nil {
				return nil
			}
			return write(last)
		}
	}
	for _, e := range rover {
		for _, c := range d.corrections {
			if err := c.advance(e.time, d.nav); err != nil {
				return err
			}
		}
		if len(e.obs) == 0 {
			continue
		}
		res := s.Process(engine.Epoch{Rover: e.obs, Base: m.match(e.time)}, d.nav)
		if res.Solution.Status != solution.None {
			if err := emit(&located{res.Solution, res.Base}); err != nil {
				return err
			}
			if err := out.writeStat(j.Config, res); err != nil {
				return err
			}
		}
		if rec != nil {
			out.buf = rec.AppendEpoch(out.buf[:0], e.time)
			if _, err := out.kf.Write(out.buf); err != nil {
				return err
			}
		}
	}
	if rec != nil {
		if _, err := out.kf.Write(rec.AppendTrailer(nil)); err != nil {
			return err
		}
	}
	if held == nil {
		return nil
	}
	if n, ok := s.ResolveSession(&held.Solution); ok {
		fmt.Fprintf(j.Stderr, "session ambiguity resolution: fixed %d of %d\n", n.Fixed, n.Total)
	} else {
		fmt.Fprintf(j.Stderr, "warning: session ambiguity resolution failed (fixed %d of %d); the last solution is used as is\n", n.Fixed, n.Total)
	}
	return write(held)
}

// lastSolution は、スタティックで1つだけ書く解(out-solstatic=single)。
type lastSolution struct{ located }

// add は、解の種類がこれまでより悪くなければ、s を採用する。時刻は、採用したうちで最も早いものにする。
func (l *lastSolution) add(s *located) {
	rank := [...]int{solution.None: 6, solution.Fix: 1, solution.Float: 2, solution.SBAS: 3, solution.DGPS: 4,
		solution.Single: 5, solution.PPP: 1, solution.DeadReckoning: 6}
	if s.Status == solution.None || rank[s.Status] > rank[l.Status] {
		return
	}
	t := l.Time
	if l.located = *s; !t.IsZero() && t.Sub(s.Time) < 0 {
		l.Time = t
	}
}
