package rinex

import (
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// 観測の種類。
const (
	pseudorange = iota
	phase
	doppler
	strength
)

// dataColumn は、観測の1つの欄の行き先。
type dataColumn struct {
	kind     int
	code     gnss.Code
	band     int     // 周波数の番号。無い周波数は -1
	pos      int     // Observation.Signal の添字。-1 なら使わない
	priority int     // 同じ周波数の中での優先度
	shift    float64 // 位相に足す値
}

// columns は、観測コードの並びから、欄ごとの行き先を決める。周波数ごとに最も優先する
// 信号を先頭の NumFreq 個に置き、残りの信号を後ろに詰める。
func columns(sys gnss.System, types []string, opt string) []dataColumn {
	cols := make([]dataColumn, len(types))
	for i, t := range types {
		c := dataColumn{pos: -1, band: -1}
		if t != "" {
			c.kind = max(strings.IndexByte("CLDS", t[0]), 0)
			c.code = gnss.ParseCode(t[1:])
		}
		// 対応する信号が無い欄を、MALIB は第1周波数とみなす。版2の selectPair で効く。
		c.band = 0
		if c.code != 0 {
			c.band = gnss.BandIndex(sys, c.code.Band())
			c.priority = gnss.CodePriority(sys, c.code, opt)
		}
		if c.kind == phase {
			c.shift = phaseShift(sys, c.code, opt)
		}
		cols[i] = c
	}
	assign := func(code gnss.Code, pos int) {
		for i := range cols {
			if cols[i].code == code {
				cols[i].pos = pos
			}
		}
	}
	for f := range gnss.NumFreq {
		best := -1
		for i, c := range cols {
			if c.band == f && c.priority > 0 && (best < 0 || c.priority > cols[best].priority) {
				best = i
			}
		}
		if best >= 0 {
			assign(cols[best].code, f)
		}
	}
	extra := gnss.NumFreq
	for i := range cols {
		if c := cols[i]; c.code != 0 && c.priority > 0 && c.pos < 0 && extra < gnss.NumSignals {
			assign(c.code, extra)
			extra++
		}
	}
	return cols
}

// phaseShift は、"-GL2X=0.25" のような指定から、信号に足す値を求める。後の指定が勝つ。
func phaseShift(sys gnss.System, c gnss.Code, opt string) float64 {
	if c == 0 {
		return 0
	}
	key := "-" + string(sysLetters[systemIndex(sys)]) + "L" + c.String() + "="
	shift := 0.0
	for {
		_, rest, ok := strings.Cut(opt, key)
		if !ok {
			return shift
		}
		if v, ok := column.ParseFloat([]byte(rest)); ok {
			shift = v
		}
		opt = rest
	}
}

// observations は観測ファイルの本文を読む。
func (d *decoder) observations() {
	var (
		cols  [len(sysLetters)][]dataColumn
		slips [gnss.MaxSat + 1][gnss.NumSignals]bool // 間引いたエポックで起きたスリップ
		vals  []float64
		llis  []gnss.LLI
		data  []gnss.Observation
	)
	setColumns := func() {
		for i, s := range letterSystems {
			cols[i] = columns(s, d.types[i], d.opt.Codes)
		}
	}
	setColumns()
	for {
		b, ok := d.sc.next()
		if !ok {
			return
		}
		ep, ok := d.obsEpoch(b)
		if !ok {
			continue
		}
		data = data[:0]
		for i := range ep.n {
			if b, ok = d.sc.next(); !ok {
				return
			}
			switch {
			case ep.flag == 3 || ep.flag == 4: // 見出しの続き
				if len(b) >= 60 {
					d.obsHeader(b, string(b[60:]))
				}
			case ep.flag > 2: // 外部の出来事と、修正したスリップの記録。観測ではない
				if d.ver < 300 && ep.flag != 5 {
					d.skipLines(len(d.types[0]))
				}
			default:
				var sat gnss.Sat
				if d.ver < 300 {
					sat = ep.sats[i]
				} else {
					sat, _ = gnss.ParseSat(string(column.Bytes(b, 0, 3)))
				}
				o := gnss.Observation{Time: ep.time, Sat: sat, Rcv: d.opt.Receiver}
				c := cols[systemIndex(sat.System())]
				d.obsRecord(b, c, &vals, &llis)
				if sat != 0 && d.mask.Has(sat.System()) {
					fill(&o, c, vals, llis, d.ver)
					data = append(data, o)
				}
			}
		}
		if ep.flag == 3 || ep.flag == 4 {
			setColumns()
		}
		for i := range data {
			for j := range data[i].Signal {
				if data[i].Signal[j].LLI&gnss.LLISlip != 0 {
					slips[data[i].Sat][j] = true
				}
			}
		}
		if len(data) == 0 || !gtime.InSpan(ep.time, d.opt.Start, d.opt.End, d.opt.Interval) {
			continue
		}
		for i := range data {
			s := &slips[data[i].Sat]
			for j := range s {
				if s[j] {
					data[i].Signal[j].LLI |= gnss.LLISlip
				}
			}
			*s = [gnss.NumSignals]bool{}
		}
		d.out.Obs = append(d.out.Obs, data...)
	}
}

type obsEpoch struct {
	time gtime.Time
	flag int
	n    int // 続く記録の数
	sats []gnss.Sat
}

// obsEpoch はエポックの行を読む。
func (d *decoder) obsEpoch(b []byte) (ep obsEpoch, ok bool) {
	if d.ver < 300 {
		ep.n, ep.flag = column.Int(b, 29, 3), column.Int(b, 28, 1)
	} else {
		ep.n, ep.flag = column.Int(b, 32, 3), column.Int(b, 31, 1)
	}
	if ep.n <= 0 {
		return ep, false
	}
	if ep.flag >= 3 && ep.flag <= 5 {
		return ep, true
	}
	if d.ver >= 300 {
		if b[0] != '>' {
			return ep, false
		}
		ep.time, ok = column.Epoch(b, 1, 28)
	} else if ep.time, ok = column.Epoch(b, 0, 26); ok {
		ep.sats = make([]gnss.Sat, ep.n)
		for i, j := 0, 32; i < ep.n; i, j = i+1, j+3 {
			if j >= 68 {
				var more bool
				if b, more = d.sc.next(); !more {
					break
				}
				j = 32
			}
			ep.sats[i], _ = gnss.ParseSat(string(column.Bytes(b, j, 3)))
		}
	}
	if ok && d.scale == utcTime {
		ep.time = gtime.UTCToGPS(ep.time)
	}
	return ep, ok
}

// skipLines は、版2の1衛星分の記録の2行目からを読み飛ばす。
func (d *decoder) skipLines(types int) {
	for n := 5; n < types; n += 5 {
		if _, ok := d.sc.next(); !ok {
			return
		}
	}
}

// obsRecord は1衛星の記録を読む。版2では続きの行も読む。
func (d *decoder) obsRecord(b []byte, cols []dataColumn, vals *[]float64, llis *[]gnss.LLI) {
	v, l := (*vals)[:0], (*llis)[:0]
	j := 3
	if d.ver < 300 {
		j = 0
	}
	for i := range cols {
		if d.ver < 300 && j >= 80 {
			var ok bool
			if b, ok = d.sc.next(); !ok {
				for ; i < len(cols); i++ {
					v, l = append(v, 0), append(l, 0)
				}
				break
			}
			j = 0
		}
		x := column.Float(b, j, 14)
		if x != 0 {
			x += cols[i].shift
		}
		v = append(v, x)
		l = append(l, gnss.LLI(column.Int(b, j+14, 1))&(gnss.LLISlip|gnss.LLIHalfCycle))
		j += 16
	}
	*vals, *llis = v, l
}

// fill は、読んだ値を観測の信号に振り分ける。
func fill(o *gnss.Observation, cols []dataColumn, vals []float64, llis []gnss.LLI, ver int) {
	var posBuf [maxTypes + 1]int
	pos := posBuf[:len(cols)]
	for i, c := range cols {
		pos[i] = c.pos
	}
	if ver <= 211 {
		for i, c := range cols {
			pos[i] = c.band
		}
		selectPair(cols, vals, pos, 0)
		selectPair(cols, vals, pos, 1)
	}
	for i, c := range cols {
		if pos[i] < 0 || vals[i] == 0 {
			continue
		}
		s := &o.Signal[pos[i]]
		switch c.kind {
		case pseudorange:
			s.Range, s.Code = vals[i], c.code
		case phase:
			s.Phase, s.LLI = vals[i], llis[i]
		case doppler:
			s.Doppler = float32(vals[i])
		case strength:
			s.SNR = 0
			if vals[i] > 0 && vals[i] < 100 {
				s.SNR = uint16(vals[i]/0.001 + 0.5)
			}
		}
	}
}

// selectPair は、版2.11までの C1 と P1(f=0)、C2 と P2(f=1)のうち、値があって
// 優先度の高い方を周波数 f に、もう一方を追加の信号に置く。
//
// MALIB と同じく、先頭の2つの擬似距離だけを比べる。対応する信号の無い欄(GPS の C7 など)
// も第1周波数に数えるため、C1 と P1 の間にその欄があると、優先度によらず P1 が残る。
func selectPair(cols []dataColumn, vals []float64, pos []int, f int) {
	a, b := -1, -1
	for i, c := range cols {
		if c.kind != pseudorange || c.band != f {
			continue
		}
		if a < 0 {
			a = i
		} else {
			b = i
			break
		}
	}
	if b < 0 {
		return
	}
	switch hasA, hasB := vals[a] != 0, vals[b] != 0; {
	case !hasA && !hasB:
		pos[a], pos[b] = -1, -1
	case !hasB:
		pos[a], pos[b] = f, -1
	case !hasA:
		pos[a], pos[b] = -1, f
	case cols[b].priority > cols[a].priority:
		pos[b], pos[a] = f, gnss.NumFreq+f
	default:
		pos[a], pos[b] = f, gnss.NumFreq+f
	}
}
