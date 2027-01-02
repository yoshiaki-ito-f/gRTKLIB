package navstore

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Live は、リアルタイム処理の航法データ。衛星ごとに、いまの放送暦と1つ前の放送暦だけを残す。
// SSR は、受信が進むまでは、補正の対象の暦が古い方であることが多い。
//
// 測位計算には Snapshot を渡してもよい。後の Put は写しに影響しない。
type Live struct {
	Store
	eph   [gnss.MaxSat + 1][4]*Ephemeris // いまの I/NAV(Galileo のほかはすべて)、いまの F/NAV、前の I/NAV、前の F/NAV
	glo   [gnss.MaxSat + 1][2]*GLOEphemeris
	stale [gnss.MaxSat + 1][2]bool // いまの暦は前の運転で受けたもの。次に届いた暦で必ず差し替える
}

// NewLive は、空の Live を作る。
func NewLive() *Live { return new(Live) }

// Clone は、後の Put が影響しない写しを返す。
func (l *Live) Clone() *Live {
	c := *l
	c.Store = *l.Store.Snapshot()
	return &c
}

// Restart は、新しい運転を始める。前に受けた暦は、新しい暦が届くまで使う。
func (l *Live) Restart() {
	for i := range l.stale {
		l.stale[i] = [2]bool{true, true}
	}
}

// PutEphemeris は、届いた放送暦がいまのものとも前のものとも違えば、差し替える。
func (l *Live) PutEphemeris(e *Ephemeris) {
	set := 0
	if e.Sat.System() == gnss.Galileo && e.Type == 1 {
		set = 1
	}
	list := &l.eph[e.Sat]
	cur, old := list[set], list[set+2]
	differ := func(f func(*Ephemeris) bool) bool { return f(cur) && (old == nil || f(old)) }
	if cur != nil && !l.stale[e.Sat][set] &&
		!differ(func(p *Ephemeris) bool { return p.IODE != e.IODE }) &&
		!differ(func(p *Ephemeris) bool { return p.Toe.Sub(e.Toe) != 0 }) &&
		!differ(func(p *Ephemeris) bool { return p.Toc.Sub(e.Toc) != 0 }) {
		return
	}
	list[set], list[set+2] = e, cur
	l.stale[e.Sat][set] = false
	l.Store.eph[e.Sat] = compact(list[:])
}

// PutGLOEphemeris は、届いた GLONASS の放送暦がいまのものとも前のものとも違えば、差し替える。
func (l *Live) PutGLOEphemeris(e *GLOEphemeris) {
	list := &l.glo[e.Sat]
	cur, old := list[0], list[1]
	if cur != nil && !l.stale[e.Sat][0] && (cur.IODE == e.IODE || old != nil && old.IODE == e.IODE) {
		return
	}
	*list = [2]*GLOEphemeris{e, cur}
	l.stale[e.Sat][0] = false
	l.Store.glo[e.Sat] = compact(list[:])
}

// PutSBASEphemeris は、SBAS の放送暦を、最近の2つだけ残す。
func (l *Live) PutSBASEphemeris(e *SBASEphemeris) {
	list := []*SBASEphemeris{e}
	if old := l.Store.sbas[e.Sat]; len(old) > 0 {
		if old[0].T0.Sub(e.T0) == 0 {
			old = old[1:]
		}
		list = append(list, old[:min(len(old), 1)]...)
	}
	l.Store.sbas[e.Sat] = list
}

// compact は、nil を除いた新しい並びを作る。前に渡した写しと配列を共有しない。
func compact[T any](list []*T) []*T {
	var r []*T
	for _, e := range list {
		if e != nil {
			r = append(r, e)
		}
	}
	return r
}

// PutSSR は、衛星の補正の写しを保管する。軌道と時計の IOD がそろわなければ false を返すので、渡した
// 側は次の機会に渡し直す。補正の対象の放送暦が無ければ、保管せずに捨てる。
func (l *Live) PutSSR(r Role, sat gnss.Sat, c *SSR) bool {
	if c.IOD[SSROrbit] != c.IOD[SSRClock] {
		return false
	}
	found := true
	switch sat.System() {
	case gnss.GPS, gnss.Galileo, gnss.QZSS:
		cur, old := l.eph[sat][0], l.eph[sat][2]
		found = cur != nil && cur.IODE == c.IODE || old != nil && old.IODE == c.IODE
	case gnss.GLONASS:
		cur, old := l.glo[sat][0], l.glo[sat][1]
		found = cur != nil && cur.IODE == c.IODE || old != nil && old.IODE == c.IODE
	}
	if found {
		l.Store.PutSSR(r, sat, c, c.Time[SSROrbit])
	}
	return true
}

// SetParams は、放送パラメータを差し替える。
func (s *Store) SetParams(p Params) { s.params = p }

// Current は、いまの放送暦を衛星の番号順に返す。fnav なら、Galileo の F/NAV の暦も後ろに加える。
func (l *Live) Current(fnav bool) *Broadcast {
	b := &Broadcast{Params: l.params}
	for i := range l.eph {
		if e := l.eph[i][0]; e != nil {
			b.Eph = append(b.Eph, *e)
		}
		if e := l.glo[i][0]; e != nil {
			b.GLO = append(b.GLO, *e)
		}
	}
	for i := range l.eph {
		if e := l.eph[i][1]; fnav && e != nil {
			b.Eph = append(b.Eph, *e)
		}
	}
	return b
}

// Valid は、放送暦 e を時刻 t に使えるかどうかを返す。
func (e *Ephemeris) Valid(t gtime.Time) bool {
	limit := float64(maxAgeGPS)
	switch e.Sat.System() {
	case gnss.Galileo:
		limit = maxAgeGAL
	case gnss.BeiDou:
		limit = maxAgeBDS
	}
	return !e.Toe.IsZero() && e.SVH == 0 && math.Abs(t.Sub(e.Toe)) <= limit
}

// Valid は、放送暦 e を時刻 t に使えるかどうかを返す。
func (e *GLOEphemeris) Valid(t gtime.Time) bool {
	return !e.Toe.IsZero() && e.SVH == 0 && math.Abs(t.Sub(e.Toe)) <= maxAgeGLO
}
