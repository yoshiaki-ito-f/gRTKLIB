package navstore

import (
	"math"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// 放送暦を使ってよい、基準時刻からの差の上限(s)。
const (
	maxAgeGPS  = 7201 // QZSS、NavIC も同じ
	maxAgeGAL  = 14400
	maxAgeBDS  = 21601
	maxAgeGLO  = 1800
	maxAgeSBAS = 360
)

// Role は、補正の使いみち。
type Role int

const (
	Main       Role = iota // 主に使う補正
	Substitute             // 主の補正が無いときに使う補正
	numRoles
)

// View は、測位計算から見た航法データ。
type View interface {
	// Ephemeris は、時刻 t に使う放送暦を返す。iode が負なら t に最も近いもの、
	// そうでなければ番号が一致するものを探す。
	Ephemeris(s gnss.Sat, t gtime.Time, iode int) (*Ephemeris, bool)
	GLOEphemeris(s gnss.Sat, t gtime.Time, iode int) (*GLOEphemeris, bool)
	SBASEphemeris(s gnss.Sat, t gtime.Time) (*SBASEphemeris, bool)
	// GroupDelay は、時刻によらない群遅延(s)を返す。GLONASS では、先頭が
	// L1 と L2 の差の符号を変えたもの。
	GroupDelay(s gnss.Sat) [6]float64
	// GLOChannel は GLONASS の周波数チャンネルを返す。
	GLOChannel(s gnss.Sat) (fcn int, ok bool)
	Params() *Params
	Precise() *Precise // 無ければ nil
	Biases() *Biases   // 無ければ nil
	SSR(r Role, s gnss.Sat) *SSR
	Regions() []*Region
}

// Store は、航法データを保管する。入れた値は、後から書き換えてはならない。
type Store struct {
	eph     [gnss.MaxSat + 1][]*Ephemeris
	glo     [gnss.MaxSat + 1][]*GLOEphemeris
	sbas    [gnss.MaxSat + 1][]*SBASEphemeris
	params  Params
	precise *Precise
	biases  *Biases
	ssr     [numRoles][gnss.MaxSat + 1]*SSR
	regions []*Region // 番号順
}

var _ View = (*Store)(nil)

// New は、届いた放送暦をすべて残す Store を作る。
func New() *Store { return new(Store) }

// Snapshot は、いまの内容の写しを返す。後の Put は写しに影響しない。
func (s *Store) Snapshot() *Store {
	c := *s
	c.regions = slices.Clone(s.regions)
	return &c
}

// PutEphemeris は放送暦を加える。同じ衛星の暦は、入れた順に並ぶ。
func (s *Store) PutEphemeris(e *Ephemeris) { put(&s.eph[e.Sat], e) }

// PutGLOEphemeris は GLONASS の放送暦を加える。
func (s *Store) PutGLOEphemeris(e *GLOEphemeris) { put(&s.glo[e.Sat], e) }

// PutSBASEphemeris は SBAS の放送暦を加える。
func (s *Store) PutSBASEphemeris(e *SBASEphemeris) { put(&s.sbas[e.Sat], e) }

// put は、写しと配列を共有していても、写しから見える範囲を書き換えない。
func put[T any](list *[]*T, v *T) { *list = append(*list, v) }

// PutBroadcast は、まとめて読んだ放送暦を加える。
func (s *Store) PutBroadcast(b *Broadcast) {
	for i := range b.Eph {
		s.PutEphemeris(&b.Eph[i])
	}
	for i := range b.GLO {
		s.PutGLOEphemeris(&b.GLO[i])
	}
	for i := range b.SBAS {
		s.PutSBASEphemeris(&b.SBAS[i])
	}
	s.params = b.Params
}

// PutPrecise は精密暦を差し替える。
func (s *Store) PutPrecise(p *Precise) { s.precise = p }

// PutBiases はバイアスを差し替える。
func (s *Store) PutBiases(b *Biases) { s.biases = b }

// PutSSR は、衛星の補正の写しを保管する。軌道と時計の IOD がそろわないか、時刻 now より
// 先の補正なら、保管せずに false を返す。渡した側は、次の機会に渡し直す。
func (s *Store) PutSSR(r Role, sat gnss.Sat, c *SSR, now gtime.Time) bool {
	if c.IOD[SSROrbit] != c.IOD[SSRClock] || now.Sub(c.Time[SSROrbit]) < -1e-3 {
		return false
	}
	v := *c
	s.ssr[r][sat] = &v
	return true
}

// PutRegion は、広域電離層補正の1つの領域を差し替える。
func (s *Store) PutRegion(r *Region) {
	i, found := slices.BinarySearchFunc(s.regions, r.ID, func(a *Region, id int) int { return a.ID - id })
	if found {
		s.regions[i] = r
	} else {
		s.regions = slices.Insert(s.regions, i, r)
	}
}

// Ephemeris は View を参照。
func (s *Store) Ephemeris(sat gnss.Sat, t gtime.Time, iode int) (*Ephemeris, bool) {
	sys := sat.System()
	limit := float64(maxAgeGPS)
	switch sys {
	case gnss.Galileo:
		limit = maxAgeGAL
	case gnss.BeiDou:
		limit = maxAgeBDS
	}
	return nearest(s.eph[sat], limit, iode >= 0, func(e *Ephemeris) (float64, bool) {
		age := e.Toe.Sub(t)
		switch {
		case sys == gnss.BeiDou:
			// RTCM3 の SSR(8秒単位の10ビット)と MADOCA-PPP(同じく8ビット)の番号は、
			// どちらも Toe から決まる。
			toes := int(e.Toes)
			if iode >= 0 && toes%2048 != iode*8%2048 && toes%8192 != iode {
				return 0, false
			}
		case iode >= 0 && e.IODE != iode:
			return 0, false
		}
		if sys == gnss.Galileo && (e.Code&GalileoINAV == 0 || age >= 0) { // I/NAV だけを使う
			return 0, false
		}
		return age, true
	})
}

// GLOEphemeris は View を参照。
func (s *Store) GLOEphemeris(sat gnss.Sat, t gtime.Time, iode int) (*GLOEphemeris, bool) {
	return nearest(s.glo[sat], maxAgeGLO, iode >= 0, func(e *GLOEphemeris) (float64, bool) {
		return e.Toe.Sub(t), iode < 0 || e.IODE == iode
	})
}

// SBASEphemeris は View を参照。
func (s *Store) SBASEphemeris(sat gnss.Sat, t gtime.Time) (*SBASEphemeris, bool) {
	return nearest(s.sbas[sat], maxAgeSBAS, false, func(e *SBASEphemeris) (float64, bool) { return e.T0.Sub(t), true })
}

// nearest は、age が limit 以内で最も小さい暦を返す。同じなら後のものを使う。
// first なら、条件に合う最初のものを返す。
func nearest[T any](list []*T, limit float64, first bool, age func(*T) (float64, bool)) (*T, bool) {
	var best *T
	least := limit + 1
	for _, e := range list {
		a, ok := age(e)
		if a = math.Abs(a); !ok || !(a <= limit) {
			continue
		}
		if first {
			return e, true
		}
		if a <= least {
			best, least = e, a
		}
	}
	return best, best != nil
}

// GroupDelay は View を参照。MALIB と同じく、その衛星の最初の暦の値を使う。
func (s *Store) GroupDelay(sat gnss.Sat) [6]float64 {
	if l := s.glo[sat]; len(l) > 0 {
		return [6]float64{-l[0].DTauN}
	}
	if l := s.eph[sat]; len(l) > 0 {
		return l[0].TGD
	}
	return [6]float64{}
}

// GLOChannel は View を参照。
func (s *Store) GLOChannel(sat gnss.Sat) (int, bool) {
	if sat.System() != gnss.GLONASS {
		return 0, false
	}
	if l := s.glo[sat]; len(l) > 0 {
		return l[0].FCN, true
	}
	c := s.params.GLOChannel[sat.PRN()-1]
	return c - 8, c > 0
}

// Params は View を参照。
func (s *Store) Params() *Params { return &s.params }

// Precise は View を参照。
func (s *Store) Precise() *Precise { return s.precise }

// Biases は View を参照。
func (s *Store) Biases() *Biases { return s.biases }

// SSR は View を参照。
func (s *Store) SSR(r Role, sat gnss.Sat) *SSR { return s.ssr[r][sat] }

// Regions は View を参照。
func (s *Store) Regions() []*Region { return s.regions }
