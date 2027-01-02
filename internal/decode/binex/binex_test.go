package binex

import (
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits/bitstest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

var start = gtime.Date(2026, 8, 5, 0, 0, 0)

// body は、1つの記録の本文を作る。
type body struct{ bitstest.Writer }

func (b *body) Put(nv ...int) *body {
	b.Writer.Put(nv...)
	return b
}

func (b *body) f32(v ...float64) *body {
	for _, x := range v {
		b.Put(32, int(math.Float32bits(float32(x))))
	}
	return b
}

func (b *body) f64(v ...float64) *body {
	for _, x := range v {
		u := math.Float64bits(x)
		b.Put(32, int(u>>32), 32, int(u&0xFFFFFFFF))
	}
	return b
}

// record は、本文に見出しと検査符号を付ける。
func record(id byte, b []byte) []byte {
	r := []byte{syncCode, id}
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

func send(d *Decoder, b []byte) decode.Event {
	ev := decode.None
	for _, x := range b {
		if e := d.Byte(x); e != decode.None {
			ev = e
		}
	}
	return ev
}

func newDecoder(codes string) *Decoder { return New(decode.Options{Time: start, Codes: codes}) }

func siteRecord() []byte {
	b := new(body)
	b.Put(32, 1000, 8, 4, 8, 0, 8, 0x08, 8, 4, 32, 'T'<<24|'K'<<16|'S'<<8|'C', 8, 0x1D, 8, 0).f64(1, 2, 3).Put(8, 0x1F).f64(1.5, 0.1, 0.2)
	return record(0x00, b.Buf)
}

func TestSite(t *testing.T) {
	d := newDecoder("")
	r := siteRecord()
	if ev := send(d, append([]byte{0xE2, 0xE2, 9}, r...)); ev != decode.Station {
		t.Fatal(ev)
	}
	s := d.Station()
	if s.Name != "TKSC" || s.Pos != [3]float64{1, 2, 3} || s.Delta != [3]float64{0.1, 0.2, 1.5} || s.DeltaECEF {
		t.Errorf("%+v", s)
	}
	if got := d.Time().Sub(gtime.FromGPS(0, 60001)); got != 0 {
		t.Errorf("時刻の差 %v", got)
	}
	r[8] ^= 1
	if ev := send(d, r); ev != decode.Invalid {
		t.Errorf("検査符号の誤りで %d", ev)
	}
	if ev := send(d, []byte{syncCode, 0x7F, 0xFF, 0xFF, 0, 0}); ev != decode.Invalid {
		t.Errorf("長すぎる記録で %d", ev)
	}
}

// orbit は、DeltaN から IDot までを書く。
func (b *body) orbit() *body {
	return b.f32(1e-9).f64(0.5, 0.01, 5153).f32(1, 2, 3, 4, 5, 6).f64(0.1, 0.2, 0.9).f32(1e-9, 1e-10)
}

func TestEphemeris(t *testing.T) {
	gal := func(code, svh int) []byte {
		b := new(body)
		b.Put(8, 0x04, 8, 10, 16, 2430, 32, 259200, 32, 259800).f32(1e-9, 2e-9).Put(32, 77)
		b.f32(0, 0, 1e-4).orbit().f32(3.2).Put(16, svh, 16, code)
		return record(1, b.Buf)
	}
	bds := new(body)
	bds.Put(8, 0x05, 8, 3, 16, 1074, 32, 259186, 32, 259100, 32, 259200).f32(0, 0, 1e-4).orbit()
	bds.Put(16, 2<<11|7<<6|9<<1|1, 32, 1<<25|0x3FF<<14|5<<4|3)
	irn := new(body)
	irn.Put(8, 0x07, 8, 2, 16, 1406, 32, 259186, 32, 259100, 32, 259200).f32(0, 0, 1e-4).orbit().Put(8, 0x14, 16, 0x0281)
	glo := new(body)
	glo.Put(8, 0x02, 8, 4, 16, 0, 32, 11700).f64(1e-5, 1e-12).Put(32, 11000)
	glo.f64(1, 2, 3, 4, 5, 6, 7, 8, 9).Put(8, 0, 8, -3, 8, 1, 8, 18).f64(0, 2e-9)
	sbs := new(body)
	sbs.Put(8, 0x03, 8, 129, 16, 2430, 32, 259200).f64(1e-6).f32(0).Put(32, 259190).f64(1, 2, 3, 4, 5, 6, 7, 8, 9).Put(8, 0, 8, 5, 8, 1)

	d := newDecoder("")
	for _, c := range []struct {
		name string
		rec  []byte
		ok   func() bool
	}{
		{"Galileo", gal(1<<9|5, 0), func() bool {
			e, _ := d.Ephemeris()
			return e.Sat.String() == "E11" && e.IODE == 77 && e.Type == 0 && e.SVA == 107 && e.TGD[1] == float64(float32(2e-9)) &&
				e.Toe.Sub(start) == 600 && e.Ttr == start && e.Toc == e.Toe
		}},
		{"BeiDou", record(1, bds.Buf), func() bool {
			e, _ := d.Ephemeris()
			return e.Sat.String() == "C03" && e.Type == 1 && e.SVH == 1 && e.IODC == 9 && e.IODE == 7 && e.Flag == 2 && e.SVA == 3 &&
				e.Code == 1 && e.TGD == [6]float64{5e-10} && e.Toe.Sub(start) == 14 && e.Toc == e.Toe && e.Ttr == start
		}},
		{"NavIC", record(1, irn.Buf), func() bool {
			e, _ := d.Ephemeris()
			return e.Sat.String() == "I02" && e.Week == 2430 && e.SVA == 4 && e.SVH == 2 && e.IODE == 0x81 && e.TGD[0] == 2*p2m31 &&
				e.Toe == start && e.Toc.Sub(start) == -100
		}},
		{"GLONASS", record(1, glo.Buf), func() bool {
			_, g := d.Ephemeris()
			return g != nil && g.Sat.String() == "R05" && g.FCN == -3 && g.IODE == 13 && g.TauN == -1e-5 && g.Toe.Sub(start) == 918 &&
				g.Pos == [3]float64{1e3, 4e3, 7e3} && g.Acc == [3]float64{3e3, 6e3, 9e3} && d.SBASEphemeris() == nil
		}},
		{"SBAS", record(1, sbs.Buf), func() bool {
			e := d.SBASEphemeris()
			return e != nil && e.Sat.PRN() == 129 && e.T0 == start && e.Tof.Sub(start) == -10 && e.SVA == 5
		}},
	} {
		if ev := send(d, c.rec); ev != decode.Ephemeris || !c.ok() {
			e, g := d.Ephemeris()
			t.Errorf("%s: %d %+v %+v %+v", c.name, ev, e, g, d.SBASEphemeris())
		}
		if ev := send(d, c.rec); ev != decode.None {
			t.Errorf("%s: 同じ暦で %d", c.name, ev)
		}
	}
	// F/NAV と I/NAV の選択。
	for _, c := range []struct {
		opt  string
		code int
		want decode.Event
	}{{"-GALINAV", 1 << 8, decode.None}, {"-GALINAV", 1 << 9, decode.Ephemeris}, {"-GALFNAV", 1 << 8, decode.Ephemeris}, {"-GALFNAV", 1 << 9, decode.None}} {
		if ev := send(newDecoder(c.opt), gal(c.code, 0)); ev != c.want {
			t.Errorf("%+v: %d", c, ev)
		}
	}
	if ev := send(d, record(1, []byte{0x01, 1, 2, 3})); ev != decode.Invalid {
		t.Errorf("短い暦で %d", ev)
	}
}

// obsRecord は、GLONASS の2信号(拡張の印でチャンネルを渡す)と、未定義の系の1信号を持つ観測を作る。
func obsRecord() []byte {
	w := new(body)
	w.Put(8, 0x05, 32, start0Minutes, 16, 30000, 8, 1)
	w.Put(8, 7, 1, 0, 3, 2, 4, 1) // R07
	w.Put(1, 1, 1, 0, 1, 1, 5, 1) // 1C、スリップあり
	w.Put(8, 0x80|0x04, 8, 2|(-2&0xF)<<2)
	w.Put(8, 100, 2, 1, 32, 312500000, 6, 5, 2, 0, 22, 1000, 24, -512)
	w.Put(1, 1, 1, 0, 1, 0, 5, 11) // 2C
	w.Put(8, 0x40|0x20|0x08)
	w.Put(8, 90, 2, 0, 2, 0, 20, -3000, 24, 50, 8, 3)
	w.Put(8, 1, 1, 0, 3, 1, 4, 9) // 未定義の系
	w.Put(1, 0, 1, 0, 1, 0, 5, 1, 8, 100, 2, 0, 32, 1, 6, 0, 2, 0, 22, 0)
	return record(0x7F, w.Buf)
}

const start0Minutes = 2430*7*24*60 + 3*24*60

func TestObservation(t *testing.T) {
	d := newDecoder("")
	if ev := send(d, obsRecord()); ev != decode.Observation || len(d.Observations()) != 1 {
		t.Fatal(ev, len(d.Observations()))
	}
	o := d.Observations()[0]
	a, b := o.Signal[0], o.Signal[1]
	if o.Sat.String() != "R07" || o.Time.Sub(start) != 30 || d.GLOChannels()[6] != 6 {
		t.Errorf("%+v %v", o, d.GLOChannels())
	}
	near := func(x, y float64) bool { return math.Abs(x-y) < 1e-6 }
	fa, fb := gnss.FreqG1-2*gnss.StepG1, gnss.FreqG2-2*gnss.StepG2
	if a.Code.String() != "1C" || a.LLI != 1 || a.SNR != 40100 || !near(a.Range, 2e7+0.005) || a.Doppler != -2 ||
		!near(a.Phase, (a.Range+0.02)*fa/299792458) {
		t.Errorf("L1 %+v", a)
	}
	if b.Code.String() != "2C" || b.LLI != 0 || b.SNR != 36000 || !near(b.Range, a.Range-3) || !near(b.Phase, (b.Range+0.005)*fb/299792458) {
		t.Errorf("L2 %+v", b)
	}
	// 途中で切れた観測は捨てる。
	r := obsRecord()
	if ev := send(d, record(0x7F, r[3:len(r)-20])); ev != decode.Invalid {
		t.Errorf("短い観測で %d", ev)
	}
}

func FuzzByte(f *testing.F) {
	f.Add(siteRecord()[3:], byte(0))
	f.Add(obsRecord()[3:], byte(0x7F))
	f.Add([]byte{5, 0, 0}, byte(1))
	f.Fuzz(func(t *testing.T, b []byte, id byte) {
		d := newDecoder("")
		send(d, b)
		send(d, record(id, b[:min(len(b), 4000)]))
		if len(d.Observations()) > maxObs {
			t.Error(len(d.Observations()))
		}
	})
}
