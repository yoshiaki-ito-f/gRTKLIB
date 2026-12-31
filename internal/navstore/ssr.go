package navstore

import (
	"iter"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Vendor は SSR の供給元。値は MALIB と同じ。
type Vendor uint8

const (
	NoVendor   Vendor = 0
	VendorL6   Vendor = 1 // MADOCA-PPP の L6E
	VendorRTCM Vendor = 2 // RTCM3 の SSR
)

// SSR の成分ごとの時刻、更新間隔、IOD の添字。
const (
	SSROrbit = iota
	SSRClock
	SSRHighRateClock
	SSRURA
	SSRCodeBias
	SSRPhaseBias
	numSSRParts
)

// SignalBias は、1つの信号の符号と位相のバイアス。
type SignalBias struct {
	HasCode, HasPhase bool
	Code              float32 // m
	Phase             float64 // m
	PhaseStd          float32 // m
	Discontinuity     int
}

// SSR は、1つの衛星の軌道、時計、バイアスの補正。
type SSR struct {
	Time     [numSSRParts]gtime.Time
	Interval [numSSRParts]float64 // 更新間隔(s)
	IOD      [numSSRParts]int

	IODE, IODCRC      int
	URA               int
	RegionalDatum     bool
	Vendor            Vendor
	Orbit, OrbitRate  [3]float64 // 動径、進行、直交の順。m、m/s
	Clock             [3]float64 // m、m/s、m/s²
	HighRateClock     float64    // m
	YawAngle, YawRate float64    // 度、度/s
	Bias              [gnss.MaxCode + 1]SignalBias
}

// SSRTable は、解読中の SSR を衛星ごとに持つ。解読器がメッセージの届いた成分だけを
// 書き換え、受け取る側が更新のあった衛星を取り出す。
type SSRTable struct {
	ssr     [gnss.MaxSat + 1]*SSR
	updated [gnss.MaxSat + 1]bool
}

// Edit は、書き換えるために衛星 s の SSR を返す。無ければ作る。
func (t *SSRTable) Edit(s gnss.Sat) *SSR {
	if t.ssr[s] == nil {
		t.ssr[s] = new(SSR)
	}
	return t.ssr[s]
}

// Mark は、衛星 s に更新があったことを記録する。
func (t *SSRTable) Mark(s gnss.Sat) { t.updated[s] = true }

// Updated は、更新のあった衛星を番号順に返す。中身は次の解読で変わるので、
// 保管するときは写しを取る。
func (t *SSRTable) Updated() iter.Seq2[gnss.Sat, *SSR] {
	return func(yield func(gnss.Sat, *SSR) bool) {
		for s, u := range t.updated {
			if u && !yield(gnss.Sat(s), t.ssr[s]) {
				return
			}
		}
	}
}

// Clear は、衛星 s の更新を受け取ったことにする。
func (t *SSRTable) Clear(s gnss.Sat) { t.updated[s] = false }

// MaxAreas は、1つの領域の区域の数の上限。
const MaxAreas = 32

// Region は、MADOCA-PPP の広域電離層補正(L6D)の1つの領域。
type Region struct {
	ID       int
	Alert    bool
	NumAreas int
	Areas    [MaxAreas]*Area // 添字は区域の番号。無い区域は nil
}

// Area は、1つの区域の範囲と衛星ごとの補正。
type Area struct {
	Valid  bool // 補正が届いた
	Circle bool
	Type   int        // 多項式の種類(0〜3)
	Ref    [2]float64 // 基準点の緯度と経度(度)
	Span   [2]float64 // 四角形なら緯度と経度の幅(度)、円なら半径(km)と 0
	Sats   []STEC     // 衛星の番号順
}

// STEC は、1つの衛星の視線方向の電離層補正。
type STEC struct {
	Sat  gnss.Sat
	Time gtime.Time
	SQI  int        // 品質の番号
	Coef [6]float64 // C00、C01、C10、C11、C02、C20。TECU と度
}
