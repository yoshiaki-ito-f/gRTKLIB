// Package navstore は、衛星の暦と補正の型を定め、測位計算に渡すまで保管する。
//
// 保管した値は書き換えない。更新するときは新しい値に差し替える。
package navstore

import (
	"cmp"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Ephemeris は、GLONASS と SBAS を除く衛星の放送暦。時刻はすべて GPS 時刻。
type Ephemeris struct {
	Sat           gnss.Sat
	IODE, IODC    int // Galileo は IODnav、BeiDou は AODE と AODC
	SVA, SVH      int // 精度の番号と健康状態
	Week          int // 系の週番号
	Code, Flag    int // GPS は L2 の符号と P の有無、Galileo はデータの出所
	Type          int // Galileo は 0:I/NAV 1:F/NAV、BeiDou は 0:D1 1:D2
	Toe, Toc, Ttr gtime.Time

	A, E, I0, OMG0, Omega, M0, DeltaN, OMGDot, IDot float64
	Crc, Crs, Cuc, Cus, Cic, Cis                    float64

	Toes       float64 // 週内の Toe(s)
	Fit        float64 // 有効期間(h)
	F0, F1, F2 float64 // 衛星時計の係数
	TGD        [6]float64
	ADot, NDot float64 // CNAV の追加項
}

// Ephemeris.Code のうち、Galileo の時計がどの信号の組に対応するかを表すビット。
const (
	GalileoFNAV = 1 << 8 // E5a と E1 の時計
	GalileoINAV = 1 << 9 // E5b と E1 の時計
)

// GLOEphemeris は GLONASS の放送暦。
type GLOEphemeris struct {
	Sat           gnss.Sat
	IODE          int // Tb
	FCN           int // 周波数チャンネル
	SVH, Flags    int
	SVA, Age      int
	Toe, Tof      gtime.Time
	Pos, Vel, Acc [3]float64 // m、m/s、m/s²
	TauN, GammaN  float64
	DTauN         float64 // L1 と L2 の群遅延の差(s)
}

// SBASEphemeris は SBAS 衛星の放送暦。
type SBASEphemeris struct {
	Sat           gnss.Sat
	T0, Tof       gtime.Time
	SVA, SVH      int
	Pos, Vel, Acc [3]float64
	Af0, Af1      float64
}

// Iono は、放送された電離層モデルの係数。Klobuchar は alpha 4個と beta 4個。
type Iono struct {
	GPS, QZSS, BeiDou, NavIC [8]float64
	Galileo                  [4]float64 // ai0、ai1、ai2、擾乱
}

// UTC は、放送された UTC との差の係数。並びは A0、A1、基準時刻、週、
// うるう秒、うるう秒が変わる週、日、変わった後の値、A2。
type UTC struct {
	GPS, GLONASS, Galileo, QZSS, BeiDou, NavIC, SBAS [9]float64
}

// Params は、衛星によらない放送パラメータ。
type Params struct {
	Iono Iono
	UTC  UTC
	// GLOChannel は、観測ファイルの見出しにある GLONASS の周波数チャンネル+8。
	// 添字はスロット番号-1。0 は不明。
	GLOChannel [27]int
}

// Broadcast は、放送暦をまとめたもの。
type Broadcast struct {
	Eph    []Ephemeris
	GLO    []GLOEphemeris
	SBAS   []SBASEphemeris
	Params Params
}

// Sort は、暦を送信時刻、基準時刻、衛星の順に並べ、続けて並んだ同じ暦を1つにする。
func (b *Broadcast) Sort() {
	slices.SortStableFunc(b.Eph, func(p, q Ephemeris) int {
		return cmp.Or(cmp.Compare(p.Ttr.Sec, q.Ttr.Sec), cmp.Compare(p.Toe.Sec, q.Toe.Sec), cmp.Compare(p.Sat, q.Sat))
	})
	b.Eph = slices.CompactFunc(b.Eph, func(p, q Ephemeris) bool {
		return p.Sat == q.Sat && p.IODE == q.IODE && p.Type == q.Type
	})
	slices.SortStableFunc(b.GLO, func(p, q GLOEphemeris) int {
		return cmp.Or(cmp.Compare(p.Tof.Sec, q.Tof.Sec), cmp.Compare(p.Toe.Sec, q.Toe.Sec), cmp.Compare(p.Sat, q.Sat))
	})
	b.GLO = slices.CompactFunc(b.GLO, func(p, q GLOEphemeris) bool {
		return p.Sat == q.Sat && p.Toe.Sec == q.Toe.Sec && p.SVH == q.SVH
	})
	slices.SortStableFunc(b.SBAS, func(p, q SBASEphemeris) int {
		return cmp.Or(cmp.Compare(p.Tof.Sec, q.Tof.Sec), cmp.Compare(p.T0.Sec, q.T0.Sec), cmp.Compare(p.Sat, q.Sat))
	})
	b.SBAS = slices.CompactFunc(b.SBAS, func(p, q SBASEphemeris) bool {
		return p.Sat == q.Sat && p.T0.Sec == q.T0.Sec
	})
}

// uraMax は URA の番号ごとの上限(m)。IS-GPS-200 20.3.3.3.1.3。
var uraMax = [15]float64{2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24, 48, 96, 192, 384, 768, 1536, 3072, 6144}

// URAIndex は、精度(m)を URA の番号(0〜15)に直す。
func URAIndex(v float64) int {
	for i, m := range uraMax {
		if m >= v {
			return i
		}
	}
	return len(uraMax)
}

// SISAIndex は、Galileo の精度(m)を SISA の番号に直す。範囲外は 255。
func SISAIndex(v float64) int {
	switch {
	case v < 0 || v > 6:
		return 255
	case v <= 0.5:
		return int(v / 0.01)
	case v <= 1:
		return int((v-0.5)/0.02) + 50
	case v <= 2:
		return int((v-1)/0.04) + 75
	}
	return int(float64(int(v-2))/0.16 + 100)
}

// Span は、系 systems の放送暦を使える期間を返す。暦が無ければ ok は false。
func (b *Broadcast) Span(systems gnss.System) (first, last gtime.Time, ok bool) {
	add := func(s gnss.Sat, toe gtime.Time, before, after float64) {
		if !systems.Has(s.System()) || toe.IsZero() {
			return
		}
		a, z := toe.Add(-before), toe.Add(after)
		if !ok || a.Sub(first) < 0 {
			first = a
		}
		if !ok || z.Sub(last) > 0 {
			last = z
		}
		ok = true
	}
	for i := range b.Eph {
		switch e := &b.Eph[i]; e.Sat.System() {
		case gnss.Galileo: // 基準時刻より後だけで使う
			add(e.Sat, e.Toe, 0, maxAgeGAL)
		case gnss.BeiDou:
			add(e.Sat, e.Toe, maxAgeBDS, maxAgeBDS)
		default:
			add(e.Sat, e.Toe, maxAgeGPS, maxAgeGPS)
		}
	}
	for i := range b.GLO {
		add(b.GLO[i].Sat, b.GLO[i].Toe, maxAgeGLO, maxAgeGLO)
	}
	for i := range b.SBAS {
		add(b.SBAS[i].Sat, b.SBAS[i].T0, maxAgeSBAS, maxAgeSBAS)
	}
	return first, last, ok
}
