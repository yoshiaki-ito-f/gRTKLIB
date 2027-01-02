// Package gnss は衛星番号、信号コード、周波数、観測値の型を提供する。
package gnss

import (
	"fmt"
	"strconv"
	"strings"
)

// System は測位衛星系。ビット和で複数の系を表せる。値は MALIB と同じ。
type System uint16

const (
	GPS     System = 0x001
	SBAS    System = 0x002
	GLONASS System = 0x004
	Galileo System = 0x008
	QZSS    System = 0x010
	BeiDou  System = 0x020
	NavIC   System = 0x040
	BeiDou2 System = 0x100 // BeiDou のうち第2世代。信号と補正の選択だけで使う

	NoSystem System = 0
)

// Systems は、設定で選べる系を MALIB の表示順に並べたもの。
var Systems = [...]System{GPS, GLONASS, Galileo, QZSS, BeiDou, NavIC, SBAS}

// Has は s が t のどれかを含むかどうかを返す。
func (s System) Has(t System) bool { return s&t != 0 }

func (s System) String() string {
	switch s {
	case GPS:
		return "GPS"
	case SBAS:
		return "SBAS"
	case GLONASS:
		return "GLONASS"
	case Galileo:
		return "Galileo"
	case QZSS:
		return "QZSS"
	case BeiDou:
		return "BDS"
	case BeiDou2:
		return "BDS-2"
	case NavIC:
		return "NavIC"
	}
	return fmt.Sprintf("System(%#x)", uint16(s))
}

// Sat は衛星の通し番号(1〜MaxSat)。0 は衛星なし。
// 並びは GPS、GLONASS、Galileo、QZSS、BeiDou、NavIC、SBAS の順で、
// 有効な系をすべて含む MALIB のビルドと同じ番号になる。
type Sat uint8

type satRange struct {
	sys      System
	letter   byte
	min, max int // PRN またはスロット番号
	idBase   int // 衛星名の番号 = PRN - idBase
	first    Sat // 先頭の通し番号
}

// 通し番号の割り当て。順序を変えると状態の並びが MALIB と変わる。
var satRanges = [...]satRange{
	{GPS, 'G', 1, 32, 0, 1},
	{GLONASS, 'R', 1, 27, 0, 33},
	{Galileo, 'E', 1, 36, 0, 60},
	{QZSS, 'J', 193, 202, 192, 96},
	{BeiDou, 'C', 1, 63, 0, 106},
	{NavIC, 'I', 1, 14, 0, 169},
	{SBAS, 'S', 120, 158, 100, 183},
}

// MaxSat は通し番号の最大値。
const MaxSat = 221

// NewSat は系と PRN(GLONASS はスロット番号)から通し番号を求める。
// 範囲外なら 0 を返す。BeiDou2 は BeiDou と同じ番号になる。
func NewSat(sys System, prn int) Sat {
	if sys == BeiDou2 {
		sys = BeiDou
	}
	for i := range satRanges {
		if r := &satRanges[i]; r.sys == sys && r.min <= prn && prn <= r.max {
			return r.first + Sat(prn-r.min)
		}
	}
	return 0
}

func (s Sat) lookup() *satRange {
	if s == 0 || s > MaxSat {
		return nil
	}
	for i := len(satRanges) - 1; ; i-- {
		if s >= satRanges[i].first {
			return &satRanges[i]
		}
	}
}

// Valid は番号が範囲内かどうかを返す。
func (s Sat) Valid() bool { return s >= 1 && s <= MaxSat }

// System は衛星の系を返す。範囲外なら NoSystem。
func (s Sat) System() System {
	if r := s.lookup(); r != nil {
		return r.sys
	}
	return NoSystem
}

// PRN は PRN(GLONASS はスロット番号)を返す。範囲外なら 0。
func (s Sat) PRN() int {
	if r := s.lookup(); r != nil {
		return r.min + int(s-r.first)
	}
	return 0
}

// SystemOf は、衛星アンテナの型名 block を使って BeiDou の第2世代を
// 区別した系を返す。
func (s Sat) SystemOf(block string) System {
	sys := s.System()
	if sys == BeiDou && strings.HasPrefix(block, "BEIDOU-2") {
		return BeiDou2
	}
	return sys
}

// String は "G01" のような衛星名を返す。SBAS は MALIB と同じ3桁の PRN。
func (s Sat) String() string {
	r := s.lookup()
	switch {
	case r == nil:
		return ""
	case r.sys == SBAS:
		return fmt.Sprintf("%03d", s.PRN())
	}
	return fmt.Sprintf("%c%02d", r.letter, s.PRN()-r.idBase)
}

// ParseSat は衛星名から通し番号を求める。"G01"、"G 1"、"S20" のほか、
// 数字だけなら GPS(1〜32)、SBAS(120〜158)、QZSS(193〜202)の PRN とみなす。
func ParseSat(id string) (Sat, error) {
	t := strings.TrimSpace(id)
	bad := func() (Sat, error) { return 0, fmt.Errorf("invalid satellite name: %q", id) }
	if t == "" {
		return bad()
	}
	if n, err := strconv.Atoi(t); err == nil {
		for _, sys := range [...]System{GPS, SBAS, QZSS} {
			if s := NewSat(sys, n); s != 0 {
				return s, nil
			}
		}
		return bad()
	}
	n, err := strconv.Atoi(strings.TrimSpace(t[1:]))
	if err != nil || n < 1 {
		return bad()
	}
	for i := range satRanges {
		if r := &satRanges[i]; r.letter == t[0] {
			if s := NewSat(r.sys, n+r.idBase); s != 0 {
				return s, nil
			}
		}
	}
	return bad()
}

// ClockIndex は、受信機時計の状態を系ごとに分けるときの番号(0〜6)を返す。
func (s System) ClockIndex() int {
	switch s {
	case GLONASS:
		return 1
	case Galileo:
		return 2
	case QZSS:
		return 3
	case BeiDou:
		return 4
	case NavIC:
		return 5
	case BeiDou2:
		return 6
	}
	return 0
}

// NumClocks は ClockIndex の種類の数。
const NumClocks = 7
