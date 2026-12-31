package gnss

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
)

// Override は、衛星ごとの除外と採用の指定。値は MALIB の exsats と同じ。
type Override uint8

const (
	Auto    Override = iota // 系の選択と健康状態で決める
	Exclude                 // 常に除外する
	Include                 // 健康状態にかかわらず使う
)

// maxEphVar は、使ってよい軌道と時計の誤差分散の上限(m²)。
const maxEphVar = 300.0 * 300.0

// Selection は、処理に使う衛星の選択条件。
type Selection struct {
	Systems  System
	Override [MaxSat + 1]Override // 添字は Sat
}

// Excluded は、衛星を処理から除くかどうかを返す。variance は軌道と時計の誤差分散
// (m²)、health は健康状態(負なら軌道情報なし)。sel が nil なら健康状態だけで決める。
func (sel *Selection) Excluded(s Sat, variance float64, health int) bool {
	if health < 0 {
		return true
	}
	sys := s.System()
	if sel != nil {
		switch sel.Override[s] {
		case Exclude:
			return true
		case Include:
			return false
		}
		if !sel.Systems.Has(sys) {
			return true
		}
	}
	switch sys {
	case QZSS:
		// L1C/A と L1C/B の片方だけが異常なら、放送していない側のビットとみなす。
		if ab := health & 0x11; ab == 0x01 || ab == 0x10 {
			health &^= ab
		}
	case BeiDou:
		health &^= 0x1D // 予備ビット
	case GLONASS:
		if health&9 != 0 || (health>>1)&3 == 2 {
			return true
		}
		health = 0
	}
	return health != 0 || variance > maxEphVar
}

// interp は、角度 a(刻みで割った値)で表 tab を線形補間する。表の先頭が a=1 に当たる。
func interp(tab []float64, a float64) float64 {
	f := math.Floor(a)
	a -= f
	switch {
	case f < 1:
		return tab[0]
	case f >= float64(len(tab)):
		return tab[len(tab)-1]
	}
	i := int(f)
	return float64((1-a)*tab[i-1]) + float64(a*tab[i])
}

// SNRMask は、仰角ごとの信号強度の下限(dBHz)。仰角 5、15、…、85 度の9点を補間する。
type SNRMask [9]float64

// Masked は、信号強度 snr が下限を下回るかどうかを返す。el は仰角(rad)。
func (m *SNRMask) Masked(el, snr float64) bool {
	return snr < interp(m[:], (coord.ToDeg(el)+5)/10)
}

// ElevationMask は、方位角1度ごとの仰角の下限(0.1度単位)。
type ElevationMask [360]int16

// Masked は、衛星の仰角が下限を下回るかどうかを返す。
func (m *ElevationMask) Masked(a coord.AzEl) bool {
	az := coord.ToDeg(a.Az)
	az -= float64(math.Floor(az/360) * 360)
	i := int(az)
	if i >= 360 { // 丸めで 360 度になった場合。MALIB は配列の外を読む
		i = 0
	}
	return coord.ToDeg(a.El) < float64(m[i])*0.1
}

// SNRWeight は、信号強度による観測誤差の重みの設定(1つの系の分)。
type SNRWeight struct {
	Margin    float64               // しきい値からこの値(dBHz)以上低い観測は使わない
	Ratio     float64               // しきい値を下回った 1 dBHz ごとに誤差を増やす割合
	Threshold [MaxBands][17]float64 // WeightIndex ごと、仰角 5、10、…、85 度のしきい値(dBHz)
}

// Factor は、観測誤差の分散に掛ける係数を返す。0 はその観測を使わないことを表す。
func (w *SNRWeight) Factor(sys System, c Code, el, snr float64) float64 {
	i := WeightIndex(sys, c)
	if i < 0 || (w.Margin == 0 && w.Ratio == 0) {
		return 1
	}
	th := interp(w.Threshold[i][:], coord.ToDeg(el)/5)
	switch {
	case snr < max(th-w.Margin, 0):
		return 0
	case snr < th:
		f := float64((th-snr)*w.Ratio) + 1
		return f * f
	}
	return 1
}
