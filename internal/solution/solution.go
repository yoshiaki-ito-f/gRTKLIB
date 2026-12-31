// Package solution は測位解の型と、MALIB と同じ書式での出力を提供する。
package solution

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Status は解の種類。番号は出力ファイルの Q と同じ。
type Status uint8

const (
	None Status = iota
	Fix
	Float
	SBAS
	DGPS
	Single
	PPP
	DeadReckoning
)

// Cov は対称行列の6要素。xx、yy、zz、xy、yz、zx の順。
// 書き出す桁を MALIB と揃えるため単精度で持つ。
type Cov [6]float32

// NewCov は 3×3 行列から作る。
func NewCov(m coord.Mat3) Cov {
	return Cov{float32(m[0]), float32(m[4]), float32(m[8]), float32(m[1]), float32(m[5]), float32(m[2])}
}

// Matrix は 3×3 行列を返す。
func (c *Cov) Matrix() coord.Mat3 {
	xx, yy, zz := float64(c[0]), float64(c[1]), float64(c[2])
	xy, yz, zx := float64(c[3]), float64(c[4]), float64(c[5])
	return coord.Mat3{xx, xy, zx, xy, yy, yz, zx, yz, zz}
}

// maxStd は各軸の標準偏差の最大を返す。
func (c *Cov) maxStd() float64 {
	switch {
	case c[0] > c[1] && c[0] > c[2]:
		return sqrt0(float64(c[0]))
	case c[1] > c[2]:
		return sqrt0(float64(c[1]))
	}
	return sqrt0(float64(c[2]))
}

// Solution は1エポックの解。
type Solution struct {
	Time       gtime.Time              // GPS時刻
	Pos        coord.ECEF              // m
	Vel        coord.ECEF              // m/s
	PosCov     Cov                     // m²
	VelCov     Cov                     // m²/s²
	ClockBias  [gnss.NumClocks]float64 // 受信機時計のずれ(s)。添字は System.ClockIndex
	ClockDrift float64
	Status     Status
	Substitute uint8 // 代替 PPP の状態
	NumSat     int
	Age        float32 // 補正の古さ(s)
	Ratio      float32 // 比検定の比
	Threshold  float32 // 比検定のしきい値
}

// SatStatus は1衛星の状態。NMEA の衛星情報と統計の $SAT に使う。
type SatStatus struct {
	Sat     gnss.Sat
	Used    bool // 解に使った
	AzEl    coord.AzEl
	Signals []SignalStatus
}

// SignalStatus は1信号の状態。
type SignalStatus struct {
	CodeRes  float64 // 擬似距離の残差(m)
	PhaseRes float64 // 搬送波位相の残差(m)
	Valid    bool
	SNR      uint16 // 0.001 dBHz 単位
	Fix      uint8  // アンビギュイティの状態(1:実数、2:整数、3:保持)
	Slip     gnss.LLI
	Lock     int
	Outage   int
	NumSlip  int
	NumRej   int
}

// sqrt0 は、負と NaN を 0 とみなす平方根。
func sqrt0(x float64) float64 {
	if x < 0 || x != x {
		return 0
	}
	return math.Sqrt(x)
}

// sqvar は共分散を、符号を付けたまま標準偏差の単位に直す。
func sqvar(x float64) float64 {
	if x < 0 {
		return -math.Sqrt(-x)
	}
	return math.Sqrt(x)
}
