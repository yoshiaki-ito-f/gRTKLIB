package model

import (
	"bufio"
	"bytes"
	"io"
	"math"
	"slices"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// NumAntennaFreq は、アンテナの位相特性を持つ周波数の数。添字は gnss.AntennaIndex。
const NumAntennaFreq = 12

// Antenna は、アンテナ1つの位相中心の位置と、方向による変化。
type Antenna struct {
	Type       string // 型名(受信機ではレドームを含む)
	Serial     string
	Sat        gnss.Sat   // 衛星のアンテナ。受信機なら 0
	Start, End gtime.Time // 有効期間。ゼロ値なら制限なし
	// Offset は位相中心の位置(m)。衛星では X、Y、Z、受信機では東、北、上。
	Offset [NumAntennaFreq][3]float64

	zenStart, zenStep float64 // 角度の刻み(度)。衛星では天底角、受信機では天頂角
	// pattern は、角度ごとの値(m)。方位角ごとの値がファイルにあっても、使うのは方位角に
	// よらない値だけ。MALIB も、読み取りの不具合のため同じ結果になる。
	pattern [NumAntennaFreq][]float64 // 方位角によらない値(m)
}

// Antennas は、ファイルに並ぶ順のアンテナ。
type Antennas []*Antenna

// ReadAntennas は、アンテナのファイルを、内容から形式を見分けて読む。1行目に ANTEX の
// 見出しがあれば ANTEX、無ければ NGS 形式とみなす。
func ReadAntennas(r io.Reader) (Antennas, error) {
	br := bufio.NewReader(r)
	first, _ := br.Peek(80)
	if column.Text(first, 60, 20) == "ANTEX VERSION / SYST" {
		return ReadANTEX(br)
	}
	return ReadNGS(br)
}

// ReadANTEX は、ANTEX 形式のアンテナのファイルを読む。
func ReadANTEX(r io.Reader) (Antennas, error) {
	var (
		list Antennas
		a    *Antenna
		idx  = -1
		nzen int
	)
	sc := bufio.NewScanner(r)
	sc.Buffer(nil, 1<<20)
	values := make([]float64, 1000)
	for sc.Scan() {
		b := bytes.TrimRight(sc.Bytes(), "\r")
		label := column.Text(b, 60, 20)
		if label == "START OF ANTENNA" {
			a, idx, nzen = new(Antenna), -1, 0
			continue
		}
		if a == nil {
			continue
		}
		switch label {
		case "END OF ANTENNA":
			a.complete()
			list, a = append(list, a), nil
		case "TYPE / SERIAL NO":
			a.Type, a.Serial = column.Text(b, 0, 20), column.Text(b, 20, 20)
			if len(a.Serial) <= 3 {
				a.Sat, _ = gnss.ParseSat(a.Serial)
			}
		case "ZEN1 / ZEN2 / DZEN":
			var v [3]float64
			if column.Floats(column.Bytes(b, 0, 60), v[:]) == 3 && v[2] > 0 && v[1] >= v[0] && (v[1]-v[0])/v[2] < 999 {
				a.zenStart, a.zenStep, nzen = v[0], v[2], int(math.Round((v[1]-v[0])/v[2]))+1
			}
		case "VALID FROM":
			a.Start, _ = column.Epoch(b, 0, 43)
		case "VALID UNTIL":
			a.End, _ = column.Epoch(b, 0, 43)
		case "START OF FREQUENCY":
			sys := a.Sat.System()
			if a.Sat == 0 && len(b) > 3 {
				sys = systemOf(b[3])
			}
			idx = gnss.AntennaIndex(sys, gnss.BandIndex(sys, column.Int(b, 4, 2)))
		case "END OF FREQUENCY":
			idx = -1
		case "NORTH / EAST / UP":
			var v [3]float64
			if idx < 0 || column.Floats(column.Bytes(b, 0, 60), v[:]) < 3 {
				continue
			}
			if a.Sat == 0 { // 北、東、上の順に書かれている
				v[0], v[1] = v[1], v[0]
			}
			for i := range v {
				a.Offset[idx][i] = v[i] * 1e-3
			}
		default:
			if idx < 0 || nzen == 0 || column.Text(b, 0, 8) != "   NOAZI" {
				continue
			}
			n := column.Floats(b[8:], values[:nzen])
			if n == 0 {
				continue
			}
			v := make([]float64, nzen)
			for i := range v {
				v[i] = values[min(i, n-1)] * 1e-3
			}
			a.pattern[idx] = v
		}
	}
	return list, sc.Err()
}

func systemOf(c byte) gnss.System {
	switch c {
	case 'G':
		return gnss.GPS
	case 'R':
		return gnss.GLONASS
	case 'E':
		return gnss.Galileo
	case 'J':
		return gnss.QZSS
	case 'C':
		return gnss.BeiDou
	case 'I':
		return gnss.NavIC
	}
	return gnss.NoSystem
}

// ReadNGS は、NGS 形式の受信機アンテナのファイルを読む。1つのアンテナは7行で、
// 型名、L1 の位置、仰角 90〜45 度と 40〜0 度の値、L2 の同じ3行からなる。国土地理院の
// GSI_PCV.TXT も同じ形式。型名は先頭の20文字(16文字の名前と4文字のレドーム)で、後ろは説明。
//
// 値が相対位相特性のファイル(GSI_PCV.TXT など)は、基線の両端のアンテナを同じファイルから
// 取るときだけ正しい。絶対位相特性の衛星アンテナと組み合わせてはならない。
func ReadNGS(r io.Reader) (Antennas, error) {
	var list Antennas
	var a *Antenna
	n := 0
	sc := bufio.NewScanner(r)
	for sc.Scan() {
		b := bytes.TrimRight(sc.Bytes(), "\r")
		if len(b) >= 62 && b[61] == '|' || len(b) == 0 {
			continue
		}
		if b[0] != ' ' {
			n, a = 0, &Antenna{Type: column.Text(b, 0, 20), zenStep: 5}
			a.pattern[0], a.pattern[1] = make([]float64, 19), make([]float64, 19)
		}
		if n++; a == nil || n == 1 || n > 7 {
			continue
		}
		f, part := (n-2)/3, (n-2)%3
		dst := [][]float64{a.Offset[f][:], a.pattern[f][:10], a.pattern[f][10:]}[part]
		column.Floats(b, dst)
		for i := range dst {
			dst[i] *= 1e-3
		}
		if part == 0 {
			dst[0], dst[1] = dst[1], dst[0]
		}
		if n == 7 {
			a.complete()
			list = append(list, a)
		}
	}
	return list, sc.Err()
}

// complete は、値の無い周波数を、近い周波数の値で補う。
func (a *Antenna) complete() {
	empty := func(i int) bool {
		return a.Offset[i] == [3]float64{} && !slices.ContainsFunc(a.pattern[i], func(v float64) bool { return v != 0 })
	}
	use := func(dst, src int) {
		if empty(dst) {
			a.Offset[dst], a.pattern[dst] = a.Offset[src], a.pattern[src]
		}
	}
	if a.Sat != 0 {
		if strings.Contains(a.Type, "BLOCK IIF") {
			use(2, 1)
		}
		return
	}
	for _, m := range [...][2]int{{2, 1}, {3, 0}, {4, 0}, {5, 1}, {6, 1}, {7, 1}, {8, 1}, {9, 1}, {10, 2}} {
		use(m[0], m[1])
	}
}

// Satellite は、時刻 t の衛星 s のアンテナを返す。無ければ nil。
func (l Antennas) Satellite(s gnss.Sat, t gtime.Time) *Antenna {
	for _, a := range l {
		if a.Sat == s && s != 0 && (a.Start.IsZero() || a.Start.Sub(t) <= 0) && (a.End.IsZero() || a.End.Sub(t) >= 0) {
			return a
		}
	}
	return nil
}

// Receiver は、型名 name の受信機アンテナを返す。レドームまで一致するものが無ければ、
// アンテナの名前だけで探す。無ければ nil。
func (l Antennas) Receiver(name string) *Antenna {
	words := strings.Fields(name)
	if len(words) == 0 {
		return nil
	}
	words = words[:min(len(words), 2)]
	for _, a := range l {
		if !slices.ContainsFunc(words, func(w string) bool { return !strings.Contains(a.Type, w) }) {
			return a
		}
	}
	for _, a := range l {
		if strings.HasPrefix(a.Type, words[0]) {
			return a
		}
	}
	return nil
}

// variation は、周波数 f の、天頂角か天底角 angle(度)での値(m)を返す。
func (a *Antenna) variation(f int, angle float64) float64 {
	v := a.pattern[f]
	if len(v) == 0 || a.zenStep <= 0 {
		return 0
	}
	x := (angle - a.zenStart) / a.zenStep
	i := int(math.Floor(x))
	switch {
	case i < 0:
		return v[0]
	case i >= len(v)-1:
		return v[len(v)-1]
	}
	return float64(v[i]*(1-(x-float64(i)))) + float64(v[i+1]*(x-float64(i)))
}

// ReceiverDelay は、受信機アンテナによる距離の変化(m)を周波数ごとに返す。
// delta はアンテナの偏心(東、北、上)、phase は位相特性を使うかどうか。
func (a *Antenna) ReceiverDelay(delta coord.ENU, dir coord.AzEl, phase bool) (d [NumAntennaFreq]float64) {
	sinaz, cosaz := math.Sincos(dir.Az)
	sinel, cosel := math.Sincos(dir.El)
	for f := range d {
		off := &a.Offset[f]
		// MALIB の内積と同じく、末尾の要素から足す。
		d[f] = -(float64((off[2]+delta[2])*sinel) + float64((off[1]+delta[1])*(cosaz*cosel)) + float64((off[0]+delta[0])*(sinaz*cosel)))
		if phase {
			d[f] += a.variation(f, 90-coord.ToDeg(dir.El))
		}
	}
	return d
}

// SatelliteDelay は、衛星アンテナの位相特性による距離の変化(m)を周波数ごとに返す。
// nadir は衛星から見た天底角(rad)。
func (a *Antenna) SatelliteDelay(nadir float64) (d [NumAntennaFreq]float64) {
	for f := range d {
		d[f] = a.variation(f, coord.ToDeg(nadir))
	}
	return d
}
