// Package bias は、衛星と受信機のバイアスのファイルを読む。
package bias

import (
	"bufio"
	"bytes"
	"io"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const ns = 1e-9 * coord.C // 1 ns に当たる距離(m)

func scan(r io.Reader, line func(b []byte)) error {
	sc := bufio.NewScanner(r)
	sc.Buffer(nil, 1<<20)
	for sc.Scan() {
		line(bytes.TrimRight(sc.Bytes(), "\r"))
	}
	return sc.Err()
}

// ReadSINEX は、BIAS-SINEX 形式のファイルを読み、読んだバイアスの数を返す。
// 前に読んだ BIAS-SINEX の値は捨てる。
func ReadSINEX(r io.Reader, out *navstore.Biases) (n int, err error) {
	clear(out.Code[:])
	clear(out.Phase[:])
	out.Station = map[string]*navstore.StationBias{}
	solution := false
	err = scan(r, func(b []byte) {
		switch {
		case len(b) == 0 || b[0] == '*':
		case b[0] == '+':
			solution = bytes.HasPrefix(b, []byte("+BIAS/SOLUTION"))
		case b[0] == '-':
			solution = false
		case solution && len(b) >= 91:
			if sinexRecord(b, out) {
				n++
			}
		}
	})
	return n, err
}

func sinexRecord(b []byte, out *navstore.Biases) bool {
	var rec navstore.BiasRecord
	switch column.Text(b, 1, 4) {
	case "DSB":
		rec.Kind = navstore.BiasDSB
	case "ISB":
		rec.Kind = navstore.BiasISB
	case "OSB":
		rec.Kind = navstore.BiasOSB
	default:
		return false
	}
	id, station := column.Text(b, 11, 3), column.Text(b, 15, 9)
	obs1, obs2 := column.Text(b, 25, 3), column.Text(b, 30, 3)
	if len(obs1) == 3 {
		rec.Code[0] = gnss.ParseCode(obs1[1:])
	}
	if len(obs2) == 3 && rec.Kind != navstore.BiasOSB {
		rec.Code[1] = gnss.ParseCode(obs2[1:])
	}
	var ok1, ok2 bool
	rec.Start, ok1 = sinexTime(column.Text(b, 35, 14))
	rec.End, ok2 = sinexTime(column.Text(b, 50, 14))
	if !ok1 || !ok2 {
		return false
	}
	unit := 1.0
	if column.Text(b, 65, 2) == "ns" {
		unit = ns
	}
	rec.Value, rec.Std = column.Float(b, 70, 21)*unit, column.Float(b, 92, 11)*unit
	rec.Slope, rec.SlopeStd = column.Float(b, 104, 21)*unit, column.Float(b, 126, 11)*unit

	sat, _ := gnss.ParseSat(id)
	if station == "" {
		if sat == 0 {
			return false
		}
		list := &out.Phase[sat]
		if strings.HasPrefix(obs1, "C") {
			list = &out.Code[sat]
		}
		*list = append(*list, rec)
		return true
	}
	st := out.Station[station]
	if st == nil {
		st = &navstore.StationBias{System: map[gnss.System][]navstore.BiasRecord{}, Sat: map[gnss.Sat][]navstore.BiasRecord{}}
		out.Station[station] = st
	}
	if sat != 0 {
		st.Sat[sat] = append(st.Sat[sat], rec)
		return true
	}
	sys := map[string]gnss.System{"G": gnss.GPS, "R": gnss.GLONASS, "E": gnss.Galileo, "J": gnss.QZSS,
		"C": gnss.BeiDou, "I": gnss.NavIC, "S": gnss.SBAS}[id]
	if sys == gnss.NoSystem {
		return false
	}
	st.System[sys] = append(st.System[sys], rec)
	return true
}

// sinexTime は「年:通日:秒」を読む。すべて 0 なら、期限の無い終わりを表す。
func sinexTime(s string) (gtime.Time, bool) {
	var v [3]int
	parts := strings.Split(s, ":")
	if len(parts) != 3 {
		return gtime.Time{}, false
	}
	for i, p := range parts {
		n, err := strconv.Atoi(strings.TrimSpace(p))
		if err != nil {
			return gtime.Time{}, false
		}
		v[i] = n
	}
	if v == [3]int{} {
		return gtime.Date(2099, 1, 1, 0, 0, 0), true
	}
	t := gtime.Date(v[0], 1, 1, 0, 0, 0)
	return t.Add(float64((v[1]-1)*86400 + v[2])), !t.IsZero()
}

// fcbSignals は、FCB の3つの値(L1、L2、L5)を使う信号。
var fcbSignals = map[gnss.System][3][]string{
	gnss.GPS:     {{"1C", "1P", "1W", "1Y", "1M"}, {"2C", "2D", "2S", "2L", "2X", "2P", "2W", "2Y", "2M"}, {"5I", "5Q", "5X"}},
	gnss.Galileo: {{"1B", "1C", "1X"}, {}, {"5I", "5Q", "5X"}},
	gnss.QZSS:    {{"1C", "1S", "1L", "1X"}, {"2S", "2L", "2X"}, {"5I", "5Q", "5X"}},
	gnss.BeiDou:  {{"2I", "2Q", "2X", "1D", "1P", "1X"}, {"5D", "5P", "5X"}, {"6I", "6Q", "6X"}},
}

// ReadFCB は、FCB 形式(衛星の位相バイアス)のファイルを読んで加える。1行は、
// 始まりと終わりの時刻、衛星、3つの周波数の値と標準偏差(cycle)。
func ReadFCB(r io.Reader, out *navstore.Biases) error {
	return scan(r, func(b []byte) {
		if i := bytes.IndexByte(b, '#'); i >= 0 {
			b = b[:i]
		}
		f := strings.Fields(string(b))
		if len(f) < 5+4 {
			return
		}
		start, ok1 := slashTime(f[0], f[1])
		end, ok2 := slashTime(f[2], f[3])
		sat, err := gnss.ParseSat(f[4])
		var v [6]float64
		n := column.Floats([]byte(strings.Join(f[5:], " ")), v[:])
		if !ok1 || !ok2 || err != nil || n < 4 {
			return
		}
		sys := sat.System()
		for i, names := range fcbSignals[sys] {
			if 2*i+1 >= n { // 値の無い周波数
				break
			}
			for _, name := range names {
				c := gnss.ParseCode(name)
				wave := coord.C / gnss.Frequency(sys, c, 0)
				out.FCB[sat] = append(out.FCB[sat], navstore.BiasRecord{Kind: navstore.BiasOSB, Start: start, End: end,
					Code: [2]gnss.Code{c}, Value: v[2*i] * wave, Std: v[2*i+1] * wave})
			}
		}
	})
}

func slashTime(date, clock string) (gtime.Time, bool) {
	t, err := gtime.ParseCalendar(strings.NewReplacer("/", " ", ":", " ").Replace(date + " " + clock))
	return t, err == nil
}

// ReadDCB は、CODE の DCB 形式のファイルを読み、衛星の値を反映する。受信機の値は使わない。
func ReadDCB(r io.Reader, out *navstore.Biases) error {
	kind := 0
	return scan(r, func(b []byte) {
		for i, s := range [...]string{"(P1-P2)", "(P1-C1)", "(P2-C2)"} {
			if bytes.Contains(b, []byte("DIFFERENTIAL "+s+" CODE BIASES")) {
				kind = i + 1
			}
		}
		f := bytes.Fields(b)
		if kind == 0 || len(f) == 0 {
			return
		}
		v := column.Float(b, 26, 9) * ns
		sat, err := gnss.ParseSat(string(f[0]))
		if err != nil || v == 0 {
			return
		}
		d := &out.DCB[sat]
		*[...]*float64{&d.P1P2, &d.P1C1, &d.P2C2}[kind-1] = v
	})
}
