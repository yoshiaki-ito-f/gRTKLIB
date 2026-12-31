package navstore

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// BiasKind は、バイアスの表し方。
type BiasKind uint8

const (
	BiasDSB BiasKind = iota // 2つの信号の差
	BiasISB                 // 系の間の差
	BiasOSB                 // 1つの信号の値
)

// BiasRecord は、ある期間に有効なバイアス。
type BiasRecord struct {
	Kind       BiasKind
	Start, End gtime.Time
	Code       [2]gnss.Code // BiasOSB では先頭だけを使う
	Value, Std float64      // m
	Slope      float64      // m/s
	SlopeStd   float64
}

// StationBias は、1つの観測点の受信機のバイアス。
type StationBias struct {
	System map[gnss.System][]BiasRecord
	Sat    map[gnss.Sat][]BiasRecord
}

// Biases は、ファイルから読んだバイアス。
type Biases struct {
	Code, Phase [gnss.MaxSat + 1][]BiasRecord // BIAS-SINEX
	FCB         [gnss.MaxSat + 1][]BiasRecord // 位相だけ
	Station     map[string]*StationBias
	DCB         [gnss.MaxSat + 1]DCB
}

// DCB は、衛星の符号の差のバイアス(m)。
type DCB struct {
	P1P2, P1C1, P2C2 float64
}

// FindBias は、時刻 t の信号 c のバイアスを返す。複数あれば後に加えたものを使う。
func FindBias(list []BiasRecord, c gnss.Code, t gtime.Time) (*BiasRecord, bool) {
	for i := len(list) - 1; i >= 0; i-- {
		if b := &list[i]; c != 0 && b.Code[0] == c && b.Start.Sub(t) <= 0 && b.End.Sub(t) >= 0 {
			return b, true
		}
	}
	return nil, false
}
