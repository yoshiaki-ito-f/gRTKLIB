package gnss

import (
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// NumSignals は、1衛星の観測が持つ信号の数の上限。先頭の NumFreq 個が周波数の番号
// (BandIndex)に対応し、残りは同じ周波数の別の信号を入れる。
const (
	NumFreq    = 10
	NumExtra   = 5
	NumSignals = NumFreq + NumExtra
)

// LLI は搬送波位相の状態を表すビット。
type LLI uint8

const (
	LLISlip      LLI = 1 << 0 // 追尾が途切れた
	LLIHalfCycle LLI = 1 << 1 // 半周期の曖昧さが残っている
	LLIBOCTrack  LLI = 1 << 2 // BOC 追尾
	LLIHalfAdd   LLI = 1 << 6 // 半周期を足してある
	LLIHalfSub   LLI = 1 << 7 // 半周期を引いてある
)

// Signal は1信号の観測値。値のない項目は 0。
type Signal struct {
	Code    Code
	LLI     LLI
	SNR     uint16  // 信号強度(0.001 dBHz 単位)
	Phase   float64 // 搬送波位相(cycle)
	Range   float64 // 擬似距離(m)
	Doppler float32 // ドップラー周波数(Hz)
}

// SNRdB は信号強度を dBHz で返す。
func (s *Signal) SNRdB() float64 { return float64(s.SNR) * 0.001 }

// Receiver は観測した受信機。
type Receiver uint8

const (
	Rover Receiver = 1
	Base  Receiver = 2
)

// Observation は、ある時刻の1衛星の観測。
type Observation struct {
	Time   gtime.Time // 受信機の時刻(GPS時刻)
	Sat    Sat
	Rcv    Receiver
	Signal [NumSignals]Signal
}

// Station は、観測データに付いている観測点の情報。
type Station struct {
	Name, Marker              string
	Antenna, AntennaSerial    string
	Receiver, ReceiverVersion string
	ReceiverSerial            string
	AntennaSetup, ITRFYear    int
	Pos                       coord.ECEF // 概略位置。無ければ 0
	Delta                     [3]float64 // アンテナの偏心(m)。DeltaECEF なら XYZ、そうでなければ東、北、上
	DeltaECEF                 bool
	Height                    float64    // アンテナ高(m)。Delta とは別に加える
	GLOBias                   [4]float64 // GLONASS の符号と位相のずれ(m)
	GLOAligned                bool       // GLONASS の符号と位相のずれを、補正してある
}

// SortObservations は、観測を時刻、受信機、衛星の順に並べ、重複を除いたものを返す。
// 引数の並びは書き換わる。
func SortObservations(obs []Observation) []Observation {
	slices.SortStableFunc(obs, func(a, b Observation) int {
		if d := a.Time.Sub(b.Time); d < -gtime.Tolerance {
			return -1
		} else if d > gtime.Tolerance {
			return 1
		}
		if a.Rcv != b.Rcv {
			return int(a.Rcv) - int(b.Rcv)
		}
		return int(a.Sat) - int(b.Sat)
	})
	return slices.CompactFunc(obs, func(a, b Observation) bool {
		return a.Sat == b.Sat && a.Rcv == b.Rcv && a.Time.Sub(b.Time) == 0
	})
}
