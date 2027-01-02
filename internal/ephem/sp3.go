package ephem

import (
	"bufio"
	"bytes"
	"errors"
	"io"
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// ErrSP3 は、SP3 形式でないことを示す。
var ErrSP3 = errors.New("not in SP3 format")

// ReadSP3 は、SP3 形式の精密暦を読んで加える。すべて読んだ後で、p.Sort を呼ぶこと。
// 速度は使わない。
func ReadSP3(r io.Reader, p *navstore.Precise) error {
	sc := bufio.NewScanner(r)
	var (
		cur   navstore.PreciseOrbit
		open  bool // * の行を読んだ
		valid bool // 値のある衛星がある
		utc   bool
		known bool       // 時刻系の行を読んだ
		base  [2]float64 // 精度の指数の底。位置(mm)と時計(ps)
	)
	flush := func() {
		if open && valid {
			p.Orbits = append(p.Orbits, cur)
		}
		open, valid = false, false
	}
	for first := true; sc.Scan(); first = false {
		b := bytes.TrimRight(sc.Bytes(), "\r")
		if first {
			if len(b) < 3 || b[0] != '#' || b[2] != 'P' && b[2] != 'V' {
				return ErrSP3
			}
			continue
		}
		if len(b) < 3 {
			continue
		}
		switch {
		case bytes.HasPrefix(b, []byte("EOF")):
			flush()
			return nil
		case b[0] == '%' && b[1] == 'c' && !known:
			utc, known = column.Text(b, 9, 3) == "UTC", true
		case b[0] == '%' && b[1] == 'f' && base[0] == 0:
			base = [2]float64{column.Float(b, 3, 10), column.Float(b, 14, 12)}
		case b[0] == '*':
			flush()
			t, ok := column.Epoch(b, 3, 28)
			if !ok {
				continue
			}
			if utc {
				t = gtime.UTCToGPS(t)
			}
			cur, open = navstore.PreciseOrbit{Time: t}, true
		case b[0] == 'P' && open:
			id := []byte{b[1], b[2], '0'}
			if len(b) > 3 {
				id[2] = b[3]
			}
			if id[0] == ' ' {
				id[0] = 'G'
			}
			s, err := gnss.ParseSat(string(id))
			if err != nil {
				continue
			}
			q := &cur.Sat[s]
			for i := range 4 {
				v := column.Float(b, 4+14*i, 14)
				if v == 0 || math.Abs(v-999999.999999) < 1e-6 { // 値なし
					v = 0
				} else {
					valid = true
				}
				if i < 3 {
					q.Pos[i] = v * 1000
					if std := column.Float(b, 61+3*i, 2); base[0] > 0 && std > 0 {
						q.PosStd[i] = float32(math.Pow(base[0], std) * 1e-3)
					}
				} else {
					q.Clock = v * 1e-6
					if std := column.Float(b, 70, 3); base[1] > 0 && std > 0 {
						q.ClockStd = float32(math.Pow(base[1], std) * 1e-12)
					}
				}
			}
		}
	}
	flush()
	return sc.Err()
}
