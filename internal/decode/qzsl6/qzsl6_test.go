package qzsl6

import (
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits/bitstest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// 2026/08/05 00:00:00 は週内の 259200 秒。
var start = gtime.Date(2026, 8, 5, 0, 0, 0)

// messages は、本文 w を L6 メッセージに分ける。service は 0:L6E、1:L6D。
func messages(prn, service, alert int, w *bitstest.Writer) []byte {
	var out []byte
	r := bits.Reader{Buf: w.Buf}
	for first := 1; r.Pos < w.Pos; first = 0 {
		m := new(bitstest.Writer).Put(32, 0x1ACFFC1D, 8, prn, 3, 2, 2, 0, 1, service, 1, 0, 1, first, 1, alert)
		for range dataBits {
			m.Put(1, r.Int(1))
		}
		m.Put(MessageLen*8-m.Pos, 0)
		out = append(out, m.Buf...)
	}
	return out
}

func sat(id string) gnss.Sat {
	s, err := gnss.ParseSat(id)
	if err != nil {
		panic(err)
	}
	return s
}

func send(d *Decoder, b []byte) decode.Event {
	ev := decode.None
	for _, x := range b {
		ev = d.Byte(x)
	}
	return ev
}

// cssr は、GPS の2衛星(G03 と、値の無い G05)のマスク、軌道、時計、符号バイアスを作る。
func cssr() *bitstest.Writer {
	w := new(bitstest.Writer)
	w.Put(12, 4073, 4, 1, 20, 259205, 4, 5, 1, 1, 4, 9, 4, 1)
	w.Put(4, 0, 40, 1<<37|1<<35, 16, 1<<15|1<<7, 1, 1, 2, 0b11, 2, 0b01) // 1C と 2X
	w.Put(12, 4073, 4, 2, 12, 5, 4, 5, 1, 1, 4, 9)
	w.Put(8, 77, 15, 1000, 13, -500, 13, 250, 8, 78, 15, -1<<14, 13, 0, 13, 0)
	w.Put(12, 4073, 4, 3, 12, 10, 4, 2, 1, 1, 4, 9, 15, 625, 15, -1<<14)
	w.Put(12, 4073, 4, 4, 12, 10, 4, 5, 1, 0, 4, 9, 11, 50, 11, -1<<10, 11, 25)
	return w.Put(5*dataBits-w.Pos, 0)
}

func TestCompactSSR(t *testing.T) {
	d := New(decode.Options{Time: start})
	if ev := send(d, messages(204, 0, 0, cssr())); ev != decode.Correction {
		t.Fatal(ev)
	}
	got := map[gnss.Sat]*navstore.SSR{}
	for s, c := range d.SSR().Updated() {
		got[s] = c
	}
	a, b := got[sat("G03")], got[sat("G05")]
	if len(got) != 2 || a == nil || b == nil {
		t.Fatal(got)
	}
	c1, c2 := gnss.ParseCode("1C"), gnss.ParseCode("2X")
	if a.IODE != 77 || a.Orbit != [3]float64{1.6, -3.2, 1.6} || a.Clock[0] != 1 || a.IOD[navstore.SSROrbit] != 9 ||
		a.Time[navstore.SSRClock].Sub(start) != 10 || a.Interval[navstore.SSRClock] != 5 ||
		!a.Bias[c1].HasCode || a.Bias[c1].Code != 1 || a.Bias[c2].HasCode {
		t.Errorf("%+v", a)
	}
	// 値の無い軌道と時計は反映しない。
	if !b.Time[navstore.SSROrbit].IsZero() || !b.Time[navstore.SSRClock].IsZero() || b.Bias[c1].HasCode || b.Bias[c2].Code != 0.5 {
		t.Errorf("%+v", b)
	}
	if d.Time().Sub(start) != 10 {
		t.Errorf("時刻 %v", d.Time())
	}
}

func TestReject(t *testing.T) {
	alert := messages(204, 0, 1, cssr())
	if ev := send(New(decode.Options{Time: start}), alert); ev != decode.Invalid {
		t.Errorf("警報で %d", ev)
	}
	if ev := send(New(decode.Options{Time: start, Codes: "-IGNORE_MCSSR_ALERT"}), alert); ev != decode.Correction {
		t.Errorf("警報を無視しても %d", ev)
	}
	if ev := send(New(decode.Options{Time: start, Codes: "-MCSSR_PRN=205"}), messages(204, 0, 0, cssr())); ev != decode.Invalid {
		t.Errorf("指定と違う衛星で %d", ev)
	}
	// 別の衛星は、7回続いたら切り替える。
	d := New(decode.Options{Time: start})
	send(d, messages(204, 0, 0, cssr()))
	if a, b := send(d, messages(205, 0, 0, cssr())), send(d, append(messages(205, 0, 0, cssr()), messages(205, 0, 0, cssr())...)); a != decode.Invalid || b != decode.Correction {
		t.Errorf("衛星の切り替え %d %d", a, b)
	}
}

// region は、1つの円の区域に n 衛星分の補正がある L6D を作る。
func region(n int) *bitstest.Writer {
	body := new(bitstest.Writer)
	body.Put(12, 2, 4, 0, 12, 30, 4, 5, 1, 0, 4, 3, 8, 6, 5, 4, 2, 3, 5, n, 5, 0, 5, 0, 5, 0, 5, 1)
	for i := range n {
		body.Put(6, i+1, 6, 20, 14, 100+i, 12, 50, 12, -50, 10, 5, 8, 1, 8, 2)
	}
	body.Put(6, 2, 6, 9, 14, -1<<13, 12, 0, 12, 0, 10, 0, 8, 0, 8, 0) // J02 は値なし
	w := new(bitstest.Writer).Put(12, 1, 4, 0, 20, 259230, 4, 5, 1, 1, 4, 3, 8, 6, 1, 0, 16, body.Pos, 5, 1)
	w.Put(5, 4, 1, 1, 15, 3500, 16, 13500, 8, 30)
	r := bits.Reader{Buf: body.Buf}
	for range body.Pos {
		w.Put(1, r.Int(1))
	}
	return w
}

func TestIono(t *testing.T) {
	d := New(decode.Options{Time: start})
	if ev := send(d, messages(200, 1, 0, region(30))); ev != decode.Correction {
		t.Fatal(ev)
	}
	r := d.TakeRegion()
	if r == nil || d.TakeRegion() != nil || r.ID != 6 || r.NumAreas != 1 {
		t.Fatalf("%+v", r)
	}
	a := r.Areas[4]
	if !a.Valid || !a.Circle || a.Type != 3 || a.Ref != [2]float64{35, 135} || a.Span != [2]float64{300, 0} || len(a.Sats) != 30 {
		t.Fatalf("%+v", a)
	}
	s := a.Sats[29]
	if s.Sat != sat("G30") || s.SQI != 20 || s.Time.Sub(start) != 30 || s.Coef != [6]float64{129 * 0.05, 1, -1, 0.1, 0.005, 0.01} {
		t.Errorf("%+v", s)
	}
}

// 8個以上のデータ部も、位置をずらさずにつなげる。
func TestAssembler(t *testing.T) {
	const n = 11
	w := new(bitstest.Writer)
	for i := range n * dataBits / 15 {
		w.Put(15, i*7+1)
	}
	var a assembler
	a.start(n)
	r := bits.Reader{Buf: w.Buf}
	for i := range n {
		if a.add(r) != (i == n-1) {
			t.Fatalf("%d 個目", i)
		}
		r.Skip(dataBits)
	}
	got := bits.Reader{Buf: a.buf}
	for i := range n * dataBits / 15 {
		if v := got.Int(15); v != (i*7+1)&0x7FFF {
			t.Fatalf("%d 番目: %d", i, v)
		}
	}
}

func FuzzMessage(f *testing.F) {
	f.Add(cssr().Buf, 204, 0)
	f.Add(region(5).Buf, 200, 1)
	f.Fuzz(func(t *testing.T, b []byte, prn, service int) {
		if len(b) == 0 || len(b) > 8000 {
			return
		}
		d := New(decode.Options{Time: start})
		for range 2 {
			send(d, messages(prn, service, 0, &bitstest.Writer{Buf: b, Pos: len(b) * 8}))
			d.TakeRegion()
		}
	})
}
