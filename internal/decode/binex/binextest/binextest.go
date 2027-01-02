// Package binextest は、試験に使う BINEX の記録を作る。
package binextest

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits/bitstest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// Body は、1つの記録の本文を作る。
type Body struct{ bitstest.Writer }

// Put は、ビット数と値の組を順に書く。
func (b *Body) Put(nv ...int) *Body {
	b.Writer.Put(nv...)
	return b
}

// F32 は単精度の実数を書く。
func (b *Body) F32(v ...float64) *Body {
	for _, x := range v {
		b.Put(32, int(math.Float32bits(float32(x))))
	}
	return b
}

// F64 は倍精度の実数を書く。
func (b *Body) F64(v ...float64) *Body {
	for _, x := range v {
		u := math.Float64bits(x)
		b.Put(32, int(u>>32), 32, int(u&0xFFFFFFFF))
	}
	return b
}

// Record は、本文に見出しと検査符号を付ける。
func Record(id byte, b []byte) []byte {
	r := []byte{0xE2, id}
	if n := len(b); n < 128 {
		r = append(r, byte(n))
	} else {
		r = append(r, byte(n>>7)|0x80, byte(n&0x7F))
	}
	r = append(r, b...)
	if len(r)-1 < 128 {
		var c byte
		for _, x := range r[1:] {
			c ^= x
		}
		return append(r, c)
	}
	c := bits.CRC16(r[1:])
	return append(r, byte(c>>8), byte(c))
}

// GPS は、GPS の放送暦の記録を作る。Toc は Toe と同じとみなされる。
func GPS(e *navstore.Ephemeris) []byte {
	_, ttr := e.Ttr.GPS()
	b := new(Body)
	b.Put(8, 1, 8, e.Sat.PRN()-1, 16, e.Week, 32, int(ttr), 32, int(e.Toes)).F32(e.TGD[0])
	b.Put(32, e.IODC).F32(e.F2, e.F1, e.F0).Put(32, e.IODE).F32(e.DeltaN/math.Pi).F64(e.M0, e.E, math.Sqrt(e.A))
	b.F32(e.Cic, e.Crc, e.Cis, e.Crs, e.Cuc, e.Cus).F64(e.OMG0, e.Omega, e.I0).F32(e.OMGDot/math.Pi, e.IDot/math.Pi)
	b.F32(20).Put(16, e.SVH, 16, int(e.Fit))
	return Record(1, b.Buf)
}

// Observations は、GPS の L1 C/A だけの観測の記録を作る。
func Observations(t gtime.Time, obs []gnss.Observation) []byte {
	week, tow := t.GPS()
	min := math.Floor(tow / 60)
	b := new(Body)
	b.Put(8, 5, 32, week*7*24*60+int(min), 16, int(math.Round((tow-min*60)*1000)), 8, len(obs)-1)
	for i := range obs {
		s := &obs[i].Signal[0]
		n := int(math.Floor(s.Range / 0.064))
		mm := int(math.Round((s.Range - float64(n)*0.064) * 1000))
		phase := int(math.Round((s.Phase*coord.C/gnss.FreqL1 - s.Range) / 0.00002))
		if phase < -1<<21 || phase >= 1<<21 { // 擬似距離との差を表せなければ、位相なしにする
			phase = -1 << 21
		}
		b.Put(8, obs[i].Sat.PRN(), 1, 0, 3, 1, 4, 0)
		b.Put(1, 0, 1, 0, 1, 0, 5, 1, 8, int(s.SNRdB()/0.4), 2, 0, 32, n, 6, mm, 2, 0, 22, phase)
	}
	return Record(0x7F, b.Buf)
}
