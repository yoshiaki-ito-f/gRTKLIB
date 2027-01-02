package coord

import (
	_ "embed"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"os"
	"strconv"
	"strings"
)

// Geoid はジオイドモデル。
type Geoid interface {
	// Height は g の位置のジオイド高(m)を返す。モデルの範囲外なら ok は false。
	Height(g Geodetic) (h float64, ok bool)
}

// GeoidModel は外部ファイルのジオイドモデルの種類。
type GeoidModel int

const (
	GeoidEmbedded   GeoidModel = iota // 内蔵の EGM96(1度格子)
	GeoidEGM96                        // EGM96 15分格子(WW15MGH.DAC)
	GeoidEGM2008M25                   // EGM2008 2.5分格子
	GeoidEGM2008M10                   // EGM2008 1分格子
	GeoidGSI2000                      // 国土地理院 2000年版(日本付近、1×1.5分格子)
)

// egm96 は内蔵モデル。float32(リトルエンディアン)を、経度 0〜360 度の順に、
// 経度ごとに緯度 -90〜90 度の 181 個ずつ並べたもの。
//
//go:embed egm96_1deg.bin
var egm96 string

// grid は格子と、格子点の値を読む関数の組。
type grid struct {
	lon0, lat0, dlon, dlat float64
	nlon, nlat             int
	wrap                   bool // 経度方向に一周するか
	at                     func(i, j int) (float64, bool)
}

func (m *grid) Height(g Geodetic) (float64, bool) {
	lat, lon := ToDeg(g.Lat), ToDeg(g.Lon)
	if lon < 0 {
		lon += 360
	}
	if !(lon >= 0 && lon <= 360-1e-12 && lat >= -90 && lat <= 90) {
		return 0, false
	}
	a, b := (lon-m.lon0)/m.dlon, (lat-m.lat0)/m.dlat
	if a < 0 || b < 0 || (!m.wrap && a > float64(m.nlon-1)) || b > float64(m.nlat-1) {
		return 0, false
	}
	i1, j1 := int(a), int(b)
	a -= float64(i1)
	b -= float64(j1)
	i2, j2 := i1+1, min(j1+1, m.nlat-1)
	if i2 >= m.nlon {
		if m.wrap {
			i2 = 0
		} else {
			i2 = i1
		}
	}
	var y [4]float64
	for k, p := range [4][2]int{{i1, j1}, {i2, j1}, {i1, j2}, {i2, j2}} {
		v, ok := m.at(p[0], p[1])
		if !ok {
			return 0, false
		}
		y[k] = v
	}
	h := float64(y[0]*(1-a)*(1-b)) + float64(y[1]*a*(1-b)) + float64(y[2]*(1-a)*b) + float64(y[3]*a*b)
	return h, math.Abs(h) <= 200
}

// EmbeddedGeoid は内蔵のモデル。
var EmbeddedGeoid Geoid = &grid{
	lat0: -90, dlon: 1, dlat: 1, nlon: 361, nlat: 181,
	at: func(i, j int) (float64, bool) {
		k := 4 * (i*181 + j)
		u := uint32(egm96[k]) | uint32(egm96[k+1])<<8 | uint32(egm96[k+2])<<16 | uint32(egm96[k+3])<<24
		return float64(math.Float32frombits(u)), true
	},
}

// OpenGeoid はジオイドモデルのファイルを開く。GeoidEmbedded では path を使わない。
// 使い終わったら返り値の Closer を閉じる。
func OpenGeoid(model GeoidModel, path string) (Geoid, io.Closer, error) {
	if model == GeoidEmbedded {
		return EmbeddedGeoid, io.NopCloser(nil), nil
	}
	f, err := os.Open(path)
	if err != nil {
		return nil, nil, fmt.Errorf("cannot open geoid model: %w", err)
	}
	g, err := newGeoid(model, f)
	if err == nil {
		// ファイルの大きさが足りるかを、最後の格子点を読んで確かめる。
		if _, ok := g.at(g.nlon-1, g.nlat-1); !ok {
			err = errors.New("file is too short or has a different format")
		}
	}
	if err != nil {
		f.Close()
		return nil, nil, fmt.Errorf("geoid model %s: %w", path, err)
	}
	return g, f, nil
}

func newGeoid(model GeoidModel, r io.ReaderAt) (*grid, error) {
	switch model {
	case GeoidEGM96:
		return &grid{lat0: 90, dlon: 0.25, dlat: -0.25, nlon: 1440, nlat: 721, wrap: true,
			at: func(i, j int) (float64, bool) {
				var b [2]byte
				_, err := r.ReadAt(b[:], int64(2*(i+j*1440)))
				return float64(int16(binary.BigEndian.Uint16(b[:]))) * 0.01, fullRead(err)
			}}, nil
	case GeoidEGM2008M25, GeoidEGM2008M10:
		d, nlon, nlat := 2.5/60, 8640, 4321
		if model == GeoidEGM2008M10 {
			d, nlon, nlat = 1.0/60, 21600, 10801
		}
		return &grid{lat0: 90, dlon: d, dlat: -d, nlon: nlon, nlat: nlat, wrap: true,
			at: func(i, j int) (float64, bool) {
				// 各行の前後に4バイトの余分な欄がある。
				var b [4]byte
				_, err := r.ReadAt(b[:], 4*int64(i+j*(nlon+2)+1))
				return float64(math.Float32frombits(binary.LittleEndian.Uint32(b[:]))), fullRead(err)
			}}, nil
	case GeoidGSI2000:
		const nlon, nlat = 1201, 1801
		return &grid{lon0: 120, lat0: 20, dlon: 1.5 / 60, dlat: 1.0 / 60, nlon: nlon, nlat: nlat,
			at: func(i, j int) (float64, bool) {
				// 1行28個、1個9文字、行末は CR LF。先頭に見出しが1行ある。
				const nf, wf, nl = 28, 9, 28*9 + 2
				const nr = (nlon-1)/nf + 1
				var b [wf]byte
				_, err := r.ReadAt(b[:], int64(nl+j*nr*nl+i/nf*nl+i%nf*wf))
				if !fullRead(err) {
					return 0, false
				}
				v, err := strconv.ParseFloat(strings.TrimSpace(string(b[:])), 64)
				return v, err == nil && v != 999
			}}, nil
	}
	return nil, fmt.Errorf("unknown geoid model: %d", model)
}

// fullRead は、必要なバイト数を読めたかどうかを返す。ReaderAt はちょうど末尾まで
// 読んだときに EOF を返してよいが、短い読み込みとは区別できないため、
// 実装(os.File、bytes.Reader)がその場合に nil を返すことを前提とする。
func fullRead(err error) bool { return err == nil }
