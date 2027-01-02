// Package rtcm3 は、観測、放送暦、観測点の情報を、RTCM3 のメッセージにする。
//
// 時計も通信も使わない。同じ値を同じ順に渡せば、同じバイト列になる。バイト列は、コメントに書いた
// 不具合を除き、RTKLIB EX 2.5.1 と一致する。
package rtcm3

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// maxBody は、本文の長さの上限(バイト)。
const maxBody = 1023

// Kind は、メッセージの種類。
type Kind int

const (
	Unsupported Kind = iota
	Observation
	Ephemeris
	Station
)

// KindOf は、番号 msg のメッセージの種類を返す。作れない番号なら Unsupported。
func KindOf(msg int) Kind {
	switch msg {
	case 1001, 1002, 1003, 1004, 1009, 1010, 1011, 1012:
		return Observation
	case 63, 1019, 1020, 1041, 1042, 1044, 1045, 1046:
		return Ephemeris
	case 1005, 1006, 1007, 1008, 1013, 1033, 1230:
		return Station
	}
	if sys, _ := msmOf(msg); sys != 0 {
		return Observation
	}
	return Unsupported
}

// Encoder は、1つの出力の状態。追尾を始めた時刻などを、前のメッセージから引き継ぐ。
type Encoder struct {
	StationID int

	arcs     map[arcKey]*arc
	channels [gnss.MaxSat + 1]int // GLONASS の周波数チャンネル+8。0 は不明
}

type arcKey struct {
	sat  gnss.Sat
	code gnss.Code
}

// arc は、1つの信号の、続いている追尾の状態。RTKLIB は、観測の欄の番号ごとに持つので、欄に入る信号が
// 変わると、別の信号の状態を使う。
type arc struct {
	since gtime.Time // 追尾を始めた時刻
	bias  float64    // 位相から引いておく、波長の整数倍の長さ(m)
	slip  bool       // まだ知らせていない、追尾の途切れがある
}

// New は、観測点の番号が station の Encoder を作る。
func New(station int) *Encoder {
	return &Encoder{StationID: station, arcs: map[arcKey]*arc{}}
}

// SetGLOChannel は、GLONASS の衛星の周波数チャンネル(-7〜6)を教える。分からない衛星は、1009〜1012 に
// 含めず、MSM では位相とドップラーを無しにする。
func (e *Encoder) SetGLOChannel(s gnss.Sat, fcn int) {
	if s.System() == gnss.GLONASS {
		e.channels[s] = fcn + 8
	}
}

// channel は、GLONASS の周波数チャンネルを返す。
func (e *Encoder) channel(s gnss.Sat) (fcn int, ok bool) {
	c := e.channels[s]
	return c - 8, c > 0
}

func (e *Encoder) arc(s gnss.Sat, c gnss.Code) *arc {
	k := arcKey{s, c}
	a := e.arcs[k]
	if a == nil {
		a = new(arc)
		e.arcs[k] = a
	}
	return a
}

// Observe は、追尾の途切れを覚えておく。送らない時刻や系の観測も含めて、届いた観測をすべて、
// AppendObservations の前に渡す。RTKLIB は覚えないので、観測を間引くと、途切れたことが伝わらない。
func (e *Encoder) Observe(obs []gnss.Observation) {
	for i := range obs {
		for j := range obs[i].Signal {
			if s := &obs[i].Signal[j]; s.Code != 0 && s.LLI&gnss.LLISlip != 0 {
				e.arc(obs[i].Sat, s.Code).slip = true
			}
		}
	}
}

// lock は、時刻 t までの追尾時間(s)を返す。slip なら、数え直す。
func (a *arc) lock(t gtime.Time, slip bool) float64 {
	if slip || a.slip || a.since.IsZero() {
		a.since, a.slip = t, false
	}
	return t.Sub(a.since)
}

// appendMessage は、本文 w を1つのメッセージにして b に加える。長すぎるなら加えない。
func appendMessage(b []byte, w *bits.Writer) []byte {
	if len(w.Buf) > maxBody {
		return b
	}
	return append(b, w.RTCM3()...)
}

// round は、四捨五入した整数を返す。0.5 は大きいほうにする。
func round(v float64) int { return int(math.Floor(v + 0.5)) }
