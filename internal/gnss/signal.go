package gnss

import "strings"

// Code は RINEX の観測コード("1C" など)の番号。値は MALIB と同じ。0 はなし。
type Code uint8

// MaxCode は Code の最大値。
const MaxCode = 70

var codeNames = [MaxCode + 1]string{
	"", "1C", "1P", "1W", "1Y", "1M", "1N", "1S", "1L", "1E",
	"1A", "1B", "1X", "1Z", "2C", "2D", "2S", "2L", "2X", "2P",
	"2W", "2Y", "2M", "2N", "5I", "5Q", "5X", "7I", "7Q", "7X",
	"6A", "6B", "6C", "6X", "6Z", "6S", "6L", "8L", "8Q", "8X",
	"2I", "2Q", "6I", "6Q", "3I", "3Q", "3X", "1I", "1Q", "5A",
	"5B", "5C", "9A", "9B", "9C", "9X", "1D", "5D", "5P", "5Z",
	"6E", "7D", "7P", "7Z", "8D", "8P", "4A", "4B", "4X", "6D",
	"6P",
}

// ParseCode は "1C" のような2文字から Code を求める。未知なら 0。
func ParseCode(s string) Code {
	if s != "" {
		for i := 1; i <= MaxCode; i++ {
			if codeNames[i] == s {
				return Code(i)
			}
		}
	}
	return 0
}

// String は "1C" のような2文字を返す。範囲外なら空文字列。
func (c Code) String() string {
	if c > MaxCode {
		return ""
	}
	return codeNames[c]
}

// Band は周波数番号(RINEX の観測コードの1文字目。L1 なら 1)を返す。
func (c Code) Band() int {
	if s := c.String(); s != "" {
		return int(s[0] - '0')
	}
	return 0
}

// 搬送波の周波数(Hz)。
const (
	FreqL1    = 1.57542e9
	FreqL2    = 1.22760e9
	FreqL5    = 1.17645e9
	FreqE6    = 1.27875e9
	FreqE5b   = 1.20714e9
	FreqE5ab  = 1.191795e9
	FreqS     = 2.492028e9
	FreqG1    = 1.60200e9
	FreqG2    = 1.24600e9
	FreqB1I   = 1.561098e9
	FreqB2I   = 1.20714e9
	FreqB3I   = 1.26852e9
	StepG1    = 0.56250e6 // GLONASS G1 のチャンネル間隔
	StepG2    = 0.43750e6 // GLONASS G2 のチャンネル間隔
	MaxBands  = 7         // 1つの系の周波数の最大数
	MinGLOFCN = -7
	MaxGLOFCN = 6
)

type band struct {
	num  int     // 周波数番号
	freq float64 // Hz
	pri  string  // 同じ周波数の中で優先する属性(先頭ほど優先)
	ant  int     // アンテナ位相特性の表の番号
}

func bandsOf(sys System) []band {
	switch sys {
	case GPS:
		return bandsGPS
	case GLONASS:
		return bandsGLO
	case Galileo:
		return bandsGAL
	case QZSS:
		return bandsQZS
	case SBAS:
		return bandsSBS
	case BeiDou:
		return bandsBDS
	case BeiDou2:
		return bandsBD2
	case NavIC:
		return bandsIRN
	}
	return nil
}

// 系ごとの周波数。並び順が周波数の番号(0:第1周波数…)になる。
var (
	bandsGPS = []band{
		{1, FreqL1, "C", 0},
		{2, FreqL2, "PYWCMNDLSX", 1},
		{5, FreqL5, "QXI", 2},
	}
	bandsGLO = []band{
		{1, FreqG1, "CP", 3},
		{2, FreqG2, "PC", 7},
	}
	bandsGAL = []band{
		{1, FreqL1, "CBX", 0},
		{5, FreqL5, "QXI", 2},
		{7, FreqE5b, "QXI", 8},
		{6, FreqE6, "CXB", 5},
		{8, FreqE5ab, "QXI", 10},
	}
	bandsQZS = []band{
		{1, FreqL1, "LXSCE", 0},
		{5, FreqL5, "QXI", 2},
		{2, FreqL2, "LXS", 1},
		{6, FreqE6, "SEZ", 5},
	}
	bandsSBS = []band{
		{1, FreqL1, "C", 0},
		{5, FreqL5, "IQX", 2},
	}
	bandsBDS = []band{
		{2, FreqB1I, "QXI", 4},
		{6, FreqB3I, "QXIDPZ", 6},
		{7, FreqB2I, "DPZQXI", 8},
		{1, FreqL1, "PXD", 0},
		{5, FreqL5, "PXD", 2},
		{8, FreqE5ab, "PXD", 10},
	}
	bandsBD2 = []band{
		{2, FreqB1I, "QXI", 4},
		{6, FreqB3I, "QXI", 6},
		{7, FreqB2I, "QXI", 8},
	}
	bandsIRN = []band{
		{5, FreqL5, "ABCX", 2},
		{9, FreqS, "ABCX", 11},
	}
)

// BandIndex は、系の中での周波数の番号(0:第1周波数…)を返す。無ければ -1。
func BandIndex(sys System, num int) int {
	for i, b := range bandsOf(sys) {
		if b.num == num && num > 0 {
			return i
		}
	}
	return -1
}

// BandNumber は BandIndex の逆で、周波数番号を返す。無ければ 0。
func BandNumber(sys System, idx int) int {
	if b := bandsOf(sys); idx >= 0 && idx < len(b) {
		return b[idx].num
	}
	return 0
}

// AntennaIndex は、アンテナ位相特性の表で使う番号を返す。無ければ -1。
func AntennaIndex(sys System, idx int) int {
	if b := bandsOf(sys); idx >= 0 && idx < len(b) {
		return b[idx].ant
	}
	return -1
}

// Frequency は搬送波の周波数(Hz)を返す。fcn は GLONASS のチャンネル番号
// (-7〜6)で、他の系では使わない。求められなければ 0。
func Frequency(sys System, c Code, fcn int) float64 {
	return BandFrequency(sys, BandIndex(sys, c.Band()), fcn)
}

// BandFrequency は、系の中での周波数の番号 i(0:第1周波数…)から、Frequency と同じ値を返す。
func BandFrequency(sys System, i, fcn int) float64 {
	b := bandsOf(sys)
	if i < 0 || i >= len(b) {
		return 0
	}
	f := b[i].freq
	if sys == GLONASS {
		if fcn < MinGLOFCN || fcn > MaxGLOFCN {
			return 0
		}
		step := StepG1
		if i == 1 {
			step = StepG2
		}
		f += float64(step * float64(fcn))
	}
	return f
}

// CodePriority は、同じ周波数に複数の信号があるときの優先度を返す。
// 15 が最も高く、0 は使わないことを表す。
//
// opt には MALIB の RINEX オプションを渡す。"-GL2X" のように系の文字
// (G、R、E、J、S、C、I)と信号を指定すると、その周波数ではその信号だけを使う。
func CodePriority(sys System, c Code, opt string) int {
	i := BandIndex(sys, c.Band())
	if i < 0 {
		return 0
	}
	name := c.String()
	for rest := opt; ; {
		j := strings.IndexByte(rest, '-')
		if j < 0 {
			break
		}
		rest = rest[j+1:]
		if len(rest) < 4 || rest[0] != optionLetter(sys) || rest[1] != 'L' || rest[2] != name[0] {
			continue
		}
		if rest[3] == name[1] {
			return 15
		}
		return 0
	}
	if p := strings.IndexByte(bandsOf(sys)[i].pri, name[1]); p >= 0 {
		return 14 - p
	}
	return 0
}

func optionLetter(sys System) byte {
	switch sys {
	case GPS:
		return 'G'
	case GLONASS:
		return 'R'
	case Galileo:
		return 'E'
	case QZSS:
		return 'J'
	case SBAS:
		return 'S'
	case BeiDou, BeiDou2:
		return 'C'
	case NavIC:
		return 'I'
	}
	return 0
}

// 信号強度の重みで区別する信号の組。1つの周波数に複数の組があることが
// CodePriority の表と違う(GPS の L2P と L2C など)。
var weightSignals = map[System][]struct {
	num   int
	attrs string
}{
	GPS:     {{1, "C"}, {2, "PYWCMND"}, {2, "LSX"}, {5, "QXI"}},
	GLONASS: {{1, "CP"}, {2, "PC"}},
	Galileo: {{1, "CBX"}, {5, "QXI"}, {7, "QXI"}, {6, "CXB"}},
	QZSS:    {{1, "LXS"}, {5, "QXI"}, {1, "C"}, {1, "E"}, {2, "LXS"}},
	BeiDou:  {{2, "QXI"}, {6, "QXIDPZ"}, {5, "PXD"}, {7, "DPZQXI"}},
}

// WeightIndex は、信号強度の重みの表(pos1-snrwthres_*)での番号を返す。
// 対象外の信号なら -1。
func WeightIndex(sys System, c Code) int {
	if sys == BeiDou2 {
		sys = BeiDou
	}
	name := c.String()
	if name == "" {
		return -1
	}
	for i, w := range weightSignals[sys] {
		if w.num == c.Band() && strings.IndexByte(w.attrs, name[1]) >= 0 {
			return i
		}
	}
	return -1
}

// WeightSignal は WeightIndex の逆で、その組を代表する信号を返す。無ければ 0。
func WeightSignal(sys System, idx int) Code {
	w := weightSignals[sys]
	if idx < 0 || idx >= len(w) {
		return 0
	}
	return ParseCode(string([]byte{byte('0' + w[idx].num), w[idx].attrs[0]}))
}
