package model

import (
	"bufio"
	"bytes"
	"io"
	"math"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// axis は、格子の1つの軸。始まり、終わり、刻み。
type axis [3]float64

// index は、値 v に最も近い格子の番号を返す。範囲の外なら -1。
func (a axis) index(v float64) int {
	switch {
	case a[2] == 0:
		return 0
	case a[1] > 0 && (v < a[0] || a[1] < v), a[1] < 0 && (v < a[1] || a[0] < v):
		return -1
	}
	return int(math.Floor((v-a[0])/a[2] + 0.5))
}

func (a axis) count() int { return a.index(a[1]) + 1 }

// tecMap は、1つの時刻の電離層の全電子数の格子。
type tecMap struct {
	time          gtime.Time
	radius        float64 // 地球の半径(km)
	lat, lon, hgt axis    // 度、度、km
	n             [3]int
	tec, rms      []float64 // TECU
}

func (m *tecMap) at(i, j, k int) int {
	if i < 0 || i >= m.n[0] || j < 0 || j >= m.n[1] || k < 0 || k >= m.n[2] {
		return -1
	}
	return i + m.n[0]*(j+m.n[1]*k)
}

// TECMaps は、IONEX 形式の全電子数の地図。
type TECMaps struct {
	maps []*tecMap
	// DCB は、衛星の P1 と P2 のずれ(m)。最後に読んだファイルの値。
	DCB [gnss.MaxSat + 1]float64
}

// maxCells は、1枚の地図の格子の数の上限。
const maxCells = 1 << 22

// Read は、IONEX 形式のファイルを読んで加える。
func (m *TECMaps) Read(r io.Reader) error {
	sc := bufio.NewScanner(r)
	var (
		lat, lon, hgt axis
		radius        float64
		exp           = -1.0
		cur           *tecMap
		rms, header   = false, true
		aux           bool
		dcb           [gnss.MaxSat + 1]float64
	)
	triple := func(b []byte) axis {
		return axis{column.Float(b, 2, 6), column.Float(b, 8, 6), column.Float(b, 14, 6)}
	}
	for sc.Scan() {
		b := bytes.TrimRight(sc.Bytes(), "\r")
		if len(b) < 60 {
			continue
		}
		label := column.Text(b, 60, 20)
		if header {
			switch label {
			case "BASE RADIUS":
				radius = column.Float(b, 0, 8)
			case "HGT1 / HGT2 / DHGT":
				hgt = triple(b)
			case "LAT1 / LAT2 / DLAT":
				lat = triple(b)
			case "LON1 / LON2 / DLON":
				lon = triple(b)
			case "EXPONENT":
				exp = column.Float(b, 0, 6)
			case "START OF AUX DATA":
				aux = bytes.Contains(b, []byte("DIFFERENTIAL CODE BIASES"))
			case "END OF AUX DATA":
				aux = false
			case "PRN / BIAS / RMS":
				if s, err := gnss.ParseSat(column.Text(b, 3, 3)); aux && err == nil {
					dcb[s] = column.Float(b, 6, 10) * 1e-9 * coord.C
				}
			case "END OF HEADER":
				header = false
			}
			continue
		}
		switch label {
		case "START OF TEC MAP":
			cur, rms = newTECMap(lat, lon, hgt, radius), false
			if cur != nil {
				m.maps = append(m.maps, cur)
			}
		case "START OF RMS MAP":
			cur, rms = nil, true
		case "END OF TEC MAP", "END OF RMS MAP":
			cur = nil
		case "EPOCH OF CURRENT MAP":
			t, ok := column.Epoch(b, 0, 36)
			if !ok {
				continue
			}
			if !rms {
				if cur != nil {
					cur.time = t
				}
				continue
			}
			for i := len(m.maps) - 1; i >= 0 && cur == nil; i-- {
				if math.Abs(t.Sub(m.maps[i].time)) < 1 {
					cur = m.maps[i]
				}
			}
		case "LAT/LON1/LON2/DLON/H":
			if cur == nil {
				continue
			}
			lons := axis{column.Float(b, 8, 6), column.Float(b, 14, 6), column.Float(b, 20, 6)}
			i, k := cur.lat.index(column.Float(b, 2, 6)), cur.hgt.index(column.Float(b, 26, 6))
			for j := range min(lons.count(), maxCells) {
				if j%16 == 0 {
					if !sc.Scan() {
						break
					}
					b = sc.Bytes()
				}
				at := cur.at(i, cur.lon.index(lons[0]+float64(lons[2]*float64(j))), k)
				v := column.Float(b, j%16*5, 5)
				if at < 0 || v == 9999 {
					continue
				}
				v *= math.Pow(10, exp)
				if rms {
					cur.rms[at] = float64(float32(v)) // MALIB は単精度で持つ
				} else {
					cur.tec[at] = v
				}
			}
		}
	}
	m.DCB = dcb
	slices.SortStableFunc(m.maps, func(a, b *tecMap) int {
		switch d := a.time.Sub(b.time); {
		case d < 0:
			return -1
		case d > 0:
			return 1
		}
		return 0
	})
	// 同じ時刻の地図は、後から読んだものを残す。
	out := m.maps[:0]
	for _, t := range m.maps {
		if n := len(out); n > 0 && out[n-1].time.Sub(t.time) == 0 {
			out[n-1] = t
		} else {
			out = append(out, t)
		}
	}
	m.maps = out
	return sc.Err()
}

func newTECMap(lat, lon, hgt axis, radius float64) *tecMap {
	m := &tecMap{radius: radius, lat: lat, lon: lon, hgt: hgt, n: [3]int{lat.count(), lon.count(), hgt.count()}}
	if m.n[0] <= 1 || m.n[1] <= 1 || m.n[2] <= 0 || m.n[0] > maxCells || m.n[1] > maxCells || m.n[2] > maxCells ||
		m.n[0]*m.n[1] > maxCells || m.n[0]*m.n[1]*m.n[2] > maxCells {
		return nil
	}
	n := m.n[0] * m.n[1] * m.n[2]
	m.tec, m.rms = make([]float64, n), make([]float64, n)
	return m
}

// Span は、地図の最初と最後の時刻を返す。
func (m *TECMaps) Span() (first, last gtime.Time, ok bool) {
	if len(m.maps) == 0 {
		return first, last, false
	}
	return m.maps[0].time, m.maps[len(m.maps)-1].time, true
}

// interpolate は、高さの番号 k の層の、緯度と経度(rad)の値を補間する。
func (m *tecMap) interpolate(k int, lat, lon float64) (tec, rms float64, ok bool) {
	if m.lat[2] == 0 || m.lon[2] == 0 {
		return 0, 0, false
	}
	dlat, dlon := coord.ToDeg(lat)-m.lat[0], coord.ToDeg(lon)-m.lon[0]
	if m.lon[2] > 0 {
		dlon -= float64(math.Floor(dlon/360) * 360)
	} else {
		dlon += float64(math.Floor(-dlon/360) * 360)
	}
	a, b := dlat/m.lat[2], dlon/m.lon[2]
	i, j := math.Floor(a), math.Floor(b)
	a, b = a-i, b-j
	var d, r [4]float64
	inside, n := true, 0
	for c := range 4 {
		if at := m.at(int(i)+c%2, int(j)+c/2, k); at >= 0 {
			d[c], r[c] = m.tec[at], m.rms[at]
		}
		if d[c] > 0 {
			n++
		} else {
			inside = false
		}
	}
	if inside {
		w := [4]float64{(1 - a) * (1 - b), a * (1 - b), (1 - a) * b, a * b}
		for c := range 4 {
			tec += float64(w[c] * d[c])
			rms += float64(w[c] * r[c])
		}
		return tec, rms, true
	}
	// 格子の端では、最も近い点の値か、ある点の平均を使う。
	near := 0
	if a > 0.5 {
		near++
	}
	if b > 0.5 {
		near += 2
	}
	if d[near] > 0 {
		return d[near], r[near], true
	}
	if n == 0 {
		return 0, 0, false
	}
	for c := range 4 {
		if d[c] > 0 {
			tec += d[c]
			rms += r[c]
		}
	}
	return tec / float64(n), rms / float64(n), true
}

// delay は、1枚の地図による L1 の遅延(m)と分散(m²)を返す。
func (m *tecMap) delay(t gtime.Time, pos coord.Geodetic, a coord.AzEl) (d, variance float64, ok bool) {
	const fact = 40.30e16 / gnss.FreqL1 / gnss.FreqL1 // TECU を L1 の距離に直す係数
	for k := range m.n[2] {
		lat, lon, slant := PiercePoint(pos, a, m.radius, m.hgt[0]+float64(m.hgt[2]*float64(k)))
		// 電離層は太陽に対してほぼ動かないので、地球が回った分だけ経度をずらす。
		lon += 2 * math.Pi * t.Sub(m.time) / 86400
		tec, rms, ok := m.interpolate(k, lat, lon)
		if !ok {
			return 0, 0, false
		}
		d += float64(fact * slant * tec)
		variance += float64(fact * fact * slant * slant * rms * rms)
	}
	return d, variance, true
}

// Delay は、L1 の電離層遅延(m)と分散(m²)を返す。時刻の前後に地図が無いか、
// 場所が地図の外なら ok は false。
func (m *TECMaps) Delay(t gtime.Time, pos coord.Geodetic, a coord.AzEl) (d, variance float64, ok bool) {
	if a.El < 0 || pos.H < -1000 {
		return 0, 30 * 30, true
	}
	i := slices.IndexFunc(m.maps, func(x *tecMap) bool { return x.time.Sub(t) > 0 })
	if i <= 0 {
		return 0, 0, false
	}
	p, q := m.maps[i-1], m.maps[i]
	d0, v0, ok0 := p.delay(t, pos, a)
	d1, v1, ok1 := q.delay(t, pos, a)
	switch {
	case ok0 && ok1:
		w := t.Sub(p.time) / q.time.Sub(p.time)
		return float64(d0*(1-w)) + float64(d1*w), float64(v0*(1-w)) + float64(v1*w), true
	case ok0:
		return d0, v0, true
	case ok1:
		return d1, v1, true
	}
	return 0, 0, false
}
