package rtcm3

import (
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits/bitstest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// 2026/08/05 00:00:00 は週内の 259200 秒。
var start = gtime.Date(2026, 8, 5, 0, 0, 0)

func newDecoder(codes string) *Decoder {
	return New(decode.Options{Time: start, Clock: fixedClock(gtime.GPSToUTC(start)), Codes: codes})
}

func send(d *Decoder, b []byte) decode.Event {
	ev := decode.None
	for _, x := range b {
		ev = d.Byte(x)
	}
	return ev
}

func sat(t *testing.T, id string) gnss.Sat {
	t.Helper()
	s, err := gnss.ParseSat(id)
	if err != nil {
		t.Fatal(err)
	}
	return s
}

func near(a, b float64) bool { return math.Abs(a-b) <= 1e-9*math.Max(1, math.Abs(b)) }

func station(id int) []byte {
	w := new(bitstest.Writer).Put(12, 1006, 12, id, 6, 20, 4, 0)
	return w.Put(38, -10000, 2, 0, 38, 20000, 2, 0, 38, 30000, 16, 15000).RTCM3()
}

func TestFrame(t *testing.T) {
	d := newDecoder("")
	msg := station(7)
	if ev := send(d, append([]byte{0, 1, 2}, msg...)); ev != decode.Station {
		t.Fatalf("前にごみがあると読めない: %d", ev)
	}
	s := d.Station()
	if s.Name != "0007" || s.Pos != [3]float64{-1, 2, 3} || s.Height != 1.5 || !s.DeltaECEF {
		t.Errorf("%+v", s)
	}
	bad := append([]byte(nil), msg...)
	bad[10] ^= 1
	if ev := send(d, bad); ev != decode.None {
		t.Errorf("検査符号の誤りで %d", ev)
	}
	// 局の番号が変わると、最初の1つを捨ててから切り替える。
	if a, b := send(d, station(8)), send(d, station(8)); a != decode.Invalid || b != decode.Station {
		t.Errorf("局の切り替え %d %d", a, b)
	}
	if ev := send(newDecoder("-STA=9"), msg); ev != decode.Invalid {
		t.Errorf("指定と違う局で %d", ev)
	}
}

func TestAntenna(t *testing.T) {
	w := new(bitstest.Writer).Put(12, 1033, 12, 1)
	text := func(s string) {
		w.Put(8, len(s))
		for _, c := range []byte(s) {
			w.Put(8, int(c))
		}
	}
	long := "ANTENNA NAME LONGER THAN 31 CHARACTERS"
	text(long)
	w.Put(8, 3)
	for _, s := range []string{"A1", "RCV", "1.0", "R1"} {
		text(s)
	}
	d := newDecoder("")
	if ev := send(d, w.RTCM3()); ev != decode.Station {
		t.Fatal(ev)
	}
	s := d.Station()
	if s.Antenna != long || s.AntennaSetup != 3 || s.AntennaSerial != "A1" || s.Receiver != "RCV" || s.ReceiverVersion != "1.0" || s.ReceiverSerial != "R1" {
		t.Errorf("%+v", s)
	}
}

// msm4 は、1衛星の MSM4 を作る。sigs は信号番号、half は半周期の不確定の印。
func msm4(kind, tow, sat int, sigs []int, lock int, half int) []byte {
	w := new(bitstest.Writer).Put(12, kind, 12, 1, 30, tow*1000, 1, 0, 18, 0)
	for i := 1; i <= 64; i++ {
		w.Put(1, map[bool]int{true: 1}[i == sat])
	}
	mask := 0
	for _, s := range sigs {
		mask |= 1 << (32 - s)
	}
	w.Put(32, mask)
	each := func(n int, v func(i int) int) {
		for i := range sigs {
			w.Put(n, v(i))
		}
	}
	each(1, func(int) int { return 1 })
	w.Put(8, 70, 10, 512) // 70.5 ms
	each(15, func(i int) int { return i + 1 })
	each(22, func(int) int { return -(1 << 21) }) // 位相は値なし
	each(4, func(int) int { return lock })
	each(1, func(int) int { return half })
	each(6, func(i int) int { return 40 + i })
	return w.RTCM3()
}

func TestMSM(t *testing.T) {
	d := newDecoder("")
	// 1C と、2S、2X(同じ周波数)と、未定義の番号 1。
	if ev := send(d, msm4(1074, 259230, 5, []int{1, 2, 15, 17}, 3, 0)); ev != decode.Observation {
		t.Fatal(ev)
	}
	if n := len(d.Observations()); n != 1 {
		t.Fatalf("%d 衛星", n)
	}
	o := d.Observations()[0]
	rng := func(i float64) float64 { return (70.5 + i*math.Pow(2, -24)) * coord.C * 1e-3 }
	if o.Sat != sat(t, "G05") || o.Time.Sub(start) != 30 {
		t.Errorf("%v %v", o.Sat, o.Time)
	}
	// 未定義の信号が、先頭の周波数を上書きしない。
	if s := o.Signal[0]; s.Code.String() != "1C" || !near(s.Range, rng(2)) || s.Phase != 0 || s.SNR != 41000 || s.LLI != 0 {
		t.Errorf("%+v", s)
	}
	used, extra := o.Signal[1], o.Signal[gnss.NumFreq]
	if used.Code == 0 || extra.Code == 0 || used.Code.Band() != 2 && used.Code.Band() != '2' || used.Range == extra.Range {
		t.Errorf("%+v %+v", used, extra)
	}
	// 追尾時間が短くなり、半周期も不確定なら、両方の印が立つ。
	send(d, msm4(1074, 259260, 5, []int{2}, 1, 1))
	if o := d.Observations(); len(o) != 1 || o[0].Signal[0].LLI != gnss.LLISlip|gnss.LLIHalfCycle {
		t.Errorf("%+v", o)
	}
	// BeiDou の時刻は BDT。
	send(d, msm4(1124, 259276, 20, []int{2}, 1, 0))
	if o := d.Observations(); len(o) != 1 || o[0].Sat != sat(t, "C20") || o[0].Time.Sub(start) != 90 {
		t.Errorf("%+v", o)
	}
}

func TestGPSEphemeris(t *testing.T) {
	msg := func(iode int) []byte {
		w := new(bitstest.Writer).Put(12, 1019, 6, 3, 10, 2430%1024, 4, 2, 2, 1, 14, 0, 8, iode, 16, 259200/16)
		w.Put(8, 0, 16, 0, 22, 1<<11, 10, iode) // F0 = 2^-20
		w.Put(16, 32, 16, 0, 32, 1<<30, 16, 0, 32, 1<<23, 16, 0, 32, 5153<<19, 16, 259200/16)
		w.Put(16, 0, 32, 0, 16, 0, 32, 0, 16, 0, 32, 0, 24, 0, 8, 0, 6, 0, 1, 0, 1, 0)
		return w.RTCM3()
	}
	d := newDecoder("")
	if ev := send(d, msg(5)); ev != decode.Ephemeris {
		t.Fatal(ev)
	}
	e, g := d.Ephemeris()
	if g != nil || e.Sat != sat(t, "G03") || e.Week != 2430 || e.Toe != start || e.IODE != 5 || e.Fit != 4 ||
		!near(e.A, 5153*5153) || e.F0 != math.Pow(2, -20) || e.Crs != 1 || !near(e.M0, math.Pi/2) || !near(e.E, math.Pow(2, -10)) {
		t.Errorf("%+v", e)
	}
	if a, b := send(d, msg(5)), send(d, msg(6)); a != decode.None || b != decode.Ephemeris {
		t.Errorf("同じ暦 %d、新しい暦 %d", a, b)
	}
}

func TestSSR(t *testing.T) {
	d := newDecoder("")
	// 符号バイアス。2S は 2X として保管し、対応の無い 1Y(番号3)は使わない。
	w := new(bitstest.Writer).Put(12, 1059, 20, 259210, 4, 2, 1, 0, 4, 7, 20, 0, 6, 1, 6, 4)
	if ev := send(d, w.Put(5, 2, 5, 7, 14, 150, 5, 3, 14, 99).RTCM3()); ev != decode.Correction {
		t.Fatal(ev)
	}
	// 軌道と時計。
	w = new(bitstest.Writer).Put(12, 1060, 20, 259215, 4, 2, 1, 0, 1, 0, 4, 7, 20, 0, 6, 1, 6, 4, 8, 33)
	w.Put(22, 10000, 20, -2500, 20, 5000, 21, 1, 19, 1, 19, 1, 22, -20000, 21, 0, 27, 0)
	if ev := send(d, w.RTCM3()); ev != decode.Correction {
		t.Fatal(ev)
	}
	n := 0
	for s, c := range d.SSR().Updated() {
		n++
		if s != sat(t, "G04") || c.IODE != 33 || c.Orbit != [3]float64{1, -1, 2} || c.Clock[0] != -2 || c.OrbitRate != [3]float64{} ||
			c.Interval[navstore.SSROrbit] != 5 || c.IOD[navstore.SSRClock] != 7 || c.Time[navstore.SSRCodeBias].Sub(start) != 10 {
			t.Errorf("%v %+v", s, c)
		}
		for i, b := range c.Bias {
			if b.HasCode != (i == int(gnss.ParseCode("2X"))) || b.HasCode && b.Code != 1.5 {
				t.Errorf("%v %+v", gnss.Code(i), b)
			}
		}
	}
	if n != 1 {
		t.Errorf("%d 衛星", n)
	}
}

func FuzzByte(f *testing.F) {
	for _, b := range [][]byte{station(1), msm4(1077, 259230, 5, []int{2, 17}, 3, 1), msm4(1084, 0, 5, []int{2}, 3, 1)} {
		f.Add(b[3:len(b)-3], "")
	}
	f.Add(new(bitstest.Writer).Put(12, 4076, 3, 1, 8, 25, 20, 1).Buf, "-RT_INP")
	f.Fuzz(func(t *testing.T, b []byte, opt string) {
		if len(b) < 2 || len(b) > 1023 {
			return
		}
		d := newDecoder(opt)
		w := bitstest.Writer{Buf: b}
		for range 2 {
			send(d, w.RTCM3())
		}
	})
}

// すべての種類を、でたらめな本文と短すぎる本文で読んでも止まらない。
func TestAllTypes(t *testing.T) {
	d := newDecoder("")
	x := uint32(1)
	for kind := range 4096 {
		for _, n := range []int{2, 20, 60, 61, 222, 1023} {
			w := new(bitstest.Writer).Put(12, kind)
			for len(w.Buf) < n || w.Pos&7 != 0 {
				x = x*1664525 + 1013904223
				w.Put(4, int(x>>28))
			}
			send(d, w.RTCM3())
		}
	}
}
