// Package quality は、ファイルで与える仰角マスクと、時間帯ごとの衛星の除外を扱う。
package quality

import (
	"bufio"
	"io"
	"math"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// maskRange は、仰角マスクを使う、観測点からの距離の上限(m)。
const maskRange = 10.0

// maskKey は、遮蔽物の種類(S、T、V、X)と向き(H:地平線側、Z:天頂側)。
type maskKey struct{ object, kind byte }

type maskTable struct {
	step   float64   // 方位角の刻み(度)
	limits []float64 // 仰角(度)
}

type maskPoint struct {
	pos    coord.ECEF
	tables map[maskKey]maskTable
}

// Mask は、観測点ごとの、方位角による仰角マスク。
type Mask struct{ points []maskPoint }

// fields は、# から後ろを除き、カンマで区切った欄を返す。
func fields(line string) []string {
	line, _, _ = strings.Cut(line, "#")
	f := strings.Split(strings.TrimRight(line, "\r\n"), ",")
	for i := range f {
		f[i] = strings.TrimSpace(f[i])
	}
	return f
}

// ReadMask は、マスクのファイルを読む。1行は、緯度と経度(度)、高さ(m)、遮蔽物の種類、
// 向き、方位角の刻み(度)、刻みごとの仰角(度)。objects にある種類だけを使う。
func ReadMask(r io.Reader, objects string) (*Mask, error) {
	m := new(Mask)
	sc := bufio.NewScanner(r)
	sc.Buffer(nil, 1<<20)
	for sc.Scan() {
		f := fields(sc.Text())
		if len(f) < 6 || f[3] == "" || f[4] == "" {
			continue
		}
		key := maskKey{f[3][0], f[4][0]}
		step, err := strconv.Atoi(f[5])
		if err != nil || step < 1 || step > 360 || !strings.ContainsRune("STVX", rune(key.object)) || key.kind != 'H' && key.kind != 'Z' {
			continue
		}
		var v [3]float64
		for i := range v {
			v[i], _ = column.ParseFloat([]byte(f[i]))
		}
		pos := coord.Geodetic{Lat: v[0] * coord.Deg, Lon: v[1] * coord.Deg, H: v[2]}.ECEF()
		p := m.nearest(pos, 1e-9)
		if p == nil {
			m.points = append(m.points, maskPoint{pos: pos, tables: map[maskKey]maskTable{}})
			p = &m.points[len(m.points)-1]
		}
		t := maskTable{step: float64(step), limits: make([]float64, (359+step)/step)}
		for i := 0; i < len(t.limits) && i+6 < len(f); i++ {
			t.limits[i], _ = column.ParseFloat([]byte(f[i+6]))
		}
		if strings.IndexByte(objects, key.object) >= 0 {
			p.tables[key] = t
		}
	}
	return m, sc.Err()
}

// nearest は、距離が limit に満たない、最も近い点を返す。無ければ nil。
func (m *Mask) nearest(r coord.ECEF, limit float64) *maskPoint {
	var best *maskPoint
	for i := range m.points {
		if d := m.points[i].pos.Sub(r).Norm(); d < limit {
			best, limit = &m.points[i], d
		}
	}
	return best
}

// Masked は、位置 r から見て、方向 a の衛星が隠れるかどうかを返す。m が nil なら false。
func (m *Mask) Masked(r coord.ECEF, a coord.AzEl) bool {
	if m == nil {
		return false
	}
	p := m.nearest(r, maskRange)
	if p == nil {
		return false
	}
	az, el := coord.ToDeg(a.Az), coord.ToDeg(a.El)
	az -= float64(math.Floor(az/360) * 360)
	for key, t := range p.tables {
		i := min(int(az/t.step), len(t.limits)-1)
		az0 := float64(i) * t.step
		az1 := min(az0+t.step, 360)
		v0, v1 := t.limits[i], t.limits[(i+1)%len(t.limits)]
		limit := v0 + float64((az-az0)*(v1-v0)/(az1-az0))
		if key.kind == 'H' && limit > 0 && el <= limit || key.kind == 'Z' && limit < 90 && el >= limit {
			return true
		}
	}
	return false
}

type exclusion struct {
	start, end gtime.Time // ゼロ値なら制限なし
	sats       map[gnss.Sat]bool
}

// Exclusions は、時間帯ごとに使わない衛星。
type Exclusions struct{ list []exclusion }

// ReadExclusions は、除外する衛星のファイルを読む。1行は、始まりと終わりの時刻
// (GPS時刻)、衛星の並び。時刻の片方は空でもよい。
func ReadExclusions(r io.Reader) (*Exclusions, error) {
	e := new(Exclusions)
	sc := bufio.NewScanner(r)
	sc.Buffer(nil, 1<<20)
	for sc.Scan() {
		f := fields(sc.Text())
		if len(f) < 2 {
			continue
		}
		x := exclusion{start: anyTime(f[0]), end: anyTime(f[1]), sats: map[gnss.Sat]bool{}}
		if x.start.IsZero() && x.end.IsZero() {
			continue
		}
		for _, id := range f[2:] {
			if s, err := gnss.ParseSat(id); err == nil {
				x.sats[s] = true
			}
		}
		e.list = append(e.list, x)
	}
	return e, sc.Err()
}

// anyTime は、数字以外を区切りとみなして、年月日と時分秒を読む。年月日が無ければゼロ値を返す。
func anyTime(s string) gtime.Time {
	f := strings.FieldsFunc(s, func(c rune) bool { return (c < '0' || c > '9') && c != '.' })
	var v [6]float64
	for i := range min(len(f), 6) {
		v[i], _ = column.ParseFloat([]byte(f[i]))
	}
	if len(f) < 3 {
		return gtime.Time{}
	}
	return gtime.Date(int(v[0]), int(v[1]), int(v[2]), int(v[3]), int(v[4]), v[5])
}

// Excluded は、時刻 t に衛星 s を使わないかどうかを返す。e が nil なら false。
func (e *Exclusions) Excluded(t gtime.Time, s gnss.Sat) bool {
	if e == nil {
		return false
	}
	for _, x := range e.list {
		if x.sats[s] && (x.start.IsZero() || t.Sub(x.start) >= 0) && (x.end.IsZero() || t.Sub(x.end) <= 0) {
			return true
		}
	}
	return false
}
