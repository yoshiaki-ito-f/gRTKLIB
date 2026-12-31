package engine

import (
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

// pick は、周波数 band の信号のうち、追尾の種類が attrs にある最初のものを選ぶ指定。
type pick struct {
	band  byte
	attrs string
}

// maxPicks は、PPP で同時に使う信号の数の上限。
const maxPicks = 4

var (
	l1ca = pick{'1', "C"}
	l1c  = pick{'1', "LXS"}
	l1cb = pick{'1', "E"}
	l2p  = pick{'2', "PYWCMND"}
	l2c  = pick{'2', "LXS"}
	l2   = pick{'2', "PYWCMNDLXS"}
	l5   = pick{'5', "QXI"}
	e1   = pick{'1', "CBX"}
	e5b  = pick{'7', "QXI"}
	e6   = pick{'6', "CXE"}
	b1i  = pick{'2', "QXI"}
	b1c  = pick{'1', "PXD"}
	b2a  = pick{'5', "PXD"}
	b2i  = pick{'7', "QXI"}
	b3   = pick{'6', "QXIDPZ"}
	b3i  = pick{'6', "QXI"}
)

var (
	gpsPicks = map[config.GPSSignals][]pick{
		config.GPSL1CAL2P:   {l1ca, l2p},
		config.GPSL1CAL2C:   {l1ca, l2c},
		config.GPSL1CAL5:    {l1ca, l5},
		config.GPSL1CAL2:    {l1ca, l2},
		config.GPSL1CAL2PL5: {l1ca, l2p, l5},
		config.GPSL1CAL2CL5: {l1ca, l2c, l5},
	}
	galPicks = [...][]pick{{e1, l5}, {e1, e5b}, {e1, l5, e5b}, {e1, l5, e5b, e6}}
	qzsPicks = [...][]pick{{l1c, l5}, {l1ca, l2c}, {l1cb, l5}, {l1c, l5, l2c}, {l1ca, l2c, l5}, {l1cb, l2c, l5}}
	bd2Picks = map[config.BeiDouSignals][]pick{
		config.BDSB1IB3I:   {b1i, b3i},
		config.BDSB1IB2:    {b1i, b2i},
		config.BDSB1IB3IB2: {b1i, b3i, b2i},
	}
	bdsPicks = map[config.BeiDouSignals][]pick{
		config.BDSB1IB3I:   {b1i, b3},
		config.BDSB1IB2:    {b1i, b2a},
		config.BDSB1IB3IB2: {b1i, b3, b2a},
		config.BDSB1CB2a:   {b1c, b2a},
	}
	gloPicks = []pick{{'1', "CP"}, {'2', "PC"}}
)

// picks は、衛星の世代 block(アンテナの型名)に応じて使う信号の組を返す。block が
// わからなければ、系ごとの標準の組(番号 0)を使う。
func picks(sys gnss.System, block string, c *config.Signals) []pick {
	block = strings.TrimRight(block, " ")
	at := func(list [][]pick, i int) []pick {
		if i < 0 || i >= len(list) {
			return nil
		}
		return list[i]
	}
	switch sys {
	case gnss.GPS:
		return gpsPicks[map[string]config.GPSSignals{"BLOCK IIR-M": c.GPSIIRM, "BLOCK IIF": c.GPSIIF, "BLOCK IIIA": c.GPSIIIA}[block]]
	case gnss.GLONASS:
		return gloPicks
	case gnss.Galileo:
		if strings.HasPrefix(block, "GALILEO") {
			return at(galPicks[:], int(c.Galileo))
		}
		return galPicks[0]
	case gnss.QZSS:
		switch {
		case block == "QZSS", block == "QZSS-2G", block == "QZSS-2I":
			return at(qzsPicks[:], int(c.QZS1))
		case block == "QZSS-2A":
			return at(qzsPicks[:], int(c.QZS2A))
		case strings.HasPrefix(block, "QZSS-3"):
			return at(qzsPicks[:], int(c.QZS3))
		}
		return qzsPicks[0]
	case gnss.BeiDou2:
		return bd2Picks[c.BeiDou2]
	case gnss.BeiDou:
		if strings.HasPrefix(block, "BEIDOU-3") {
			return bdsPicks[c.BeiDou3]
		}
		return bdsPicks[0]
	}
	return nil
}

// selectSignals は、観測の先頭の信号を、使う信号の組で置き換える。
//
// MALIB と同じく、置き換えた結果から次の信号を探す。元の信号は、置き換えで上書きされて
// いなければ後ろに残る。
func selectSignals(o *gnss.Observation, list []pick) {
	for i, p := range list {
		var found gnss.Signal
		for _, s := range o.Signal {
			if name := s.Code.String(); len(name) == 2 && name[0] == p.band && strings.IndexByte(p.attrs, name[1]) >= 0 {
				found = s
				break
			}
		}
		o.Signal[i] = found
	}
	clear(o.Signal[len(list):max(maxPicks, len(list))])
}
