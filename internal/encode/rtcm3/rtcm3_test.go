package rtcm3

import (
	"math"
	"reflect"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	rtcm "github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

var start = gtime.Date(2026, 8, 5, 0, 0, 0)

// observe は、衛星 id の、信号 codes(空白区切り)の観測を作る。
func observe(t *testing.T, tm gtime.Time, id, codes string) gnss.Observation {
	o := gnss.Observation{Time: tm, Sat: parseSat(t, id)}
	for i, name := range strings.Fields(codes) {
		c := gnss.ParseCode(name)
		rng := 2.2e7 + 1000*float64(o.Sat.PRN()) + 3.1*float64(i)
		f := frequency(o.Sat.System(), c, 1)
		o.Signal[i] = gnss.Signal{Code: c, SNR: uint16(40000 + 1000*i), Range: rng, Phase: rng*f/coord.C + 1e5 + 0.25, Doppler: float32(-500 * f / coord.C)}
	}
	return o
}

func feed(d *rtcm.Decoder, b []byte) (events []decode.Event) {
	for _, c := range b {
		if ev := d.Byte(c); ev != decode.None {
			events = append(events, ev)
		}
	}
	return events
}

func find(o *gnss.Observation, c gnss.Code) *gnss.Signal {
	for i := range o.Signal {
		if o.Signal[i].Code == c {
			return &o.Signal[i]
		}
	}
	return new(gnss.Signal)
}

// 作ったメッセージを解読すると、刻みの範囲で元の観測に戻る。1001、1003、1009、1011 と MSM1〜3 は、Decoder が
// 使わないので、TestGolden だけで確かめる。
func TestObservationRoundTrip(t *testing.T) {
	const c, p, s, d = 1, 2, 4, 8 // 擬似距離、位相、信号強度、ドップラー
	msm := [8]int{4: c | p | s, c | p | s | d, c | p | s, c | p | s | d}
	type test struct {
		msg        int
		ids, codes string
		has        int
	}
	tests := []test{
		{1002, "G05 G31", "1C", c | p | s}, {1004, "G05 G31", "1C 2W", c | p | s},
		{1010, "R05 R24", "1C", c | p | s}, {1012, "R05 R24", "1C 2C", c | p | s},
	}
	for i, v := range [][2]string{{"G01 G32", "1C 2W 5Q"}, {"R01 R24", "1C 2P"}, {"E01 E36", "1C 5Q 7Q 6C"}, {"S20 S38", "1C 5I"}, {"J01 J07", "1C 2L 5Q"},
		{"C01 C30 C60", "2I 7I 6I 5P"}, {"I01 I10", "5A"}} {
		for form := 4; form <= 7; form++ {
			tests = append(tests, test{1070 + 10*i + form, v[0], v[1], msm[form]})
		}
	}
	for _, x := range tests {
		e, dec := New(77), rtcm.New(decode.Options{Time: start})
		for k := range 3 { // 位相は、2回目からも続く
			tm := start.Add(float64(k))
			var obs []gnss.Observation
			for _, id := range strings.Fields(x.ids) {
				o := observe(t, tm, id, x.codes)
				e.SetGLOChannel(o.Sat, 1)
				obs = append(obs, o)
			}
			if k == 0 && x.ids[0] == 'R' { // MSM4 と MSM6 は、周波数チャンネルを伝えない
				feed(dec, e.AppendObservations(nil, 1087, start.Add(-1), obs, false))
			}
			b := e.AppendObservations(nil, x.msg, tm, obs, false)
			if ev := feed(dec, b); !reflect.DeepEqual(ev, []decode.Event{decode.Observation}) {
				t.Fatalf("%d: decoded events %v", x.msg, ev)
			}
			got := dec.Observations()
			if len(got) != len(obs) {
				t.Fatalf("%d: got %d satellites", x.msg, len(got))
			}
			for i := range obs {
				if got[i].Sat != obs[i].Sat || got[i].Time.Sub(tm) != 0 {
					t.Errorf("%d: %v %v", x.msg, got[i].Sat, got[i].Time)
				}
				for j := range strings.Fields(x.codes) {
					want := obs[i].Signal[j]
					g := find(&got[i], want.Code)
					f := frequency(obs[i].Sat.System(), want.Code, 1)
					if x.has&c != 0 && (math.Abs(g.Range-want.Range) > 0.011) {
						t.Errorf("%d %v %v: range %f, want %f", x.msg, obs[i].Sat, want.Code, g.Range, want.Range)
					}
					// 位相は、整数波長だけずれてよい
					if dl := math.Remainder(g.Phase-want.Phase, 1) * coord.C / f; x.has&p != 0 && (math.Abs(dl) > 0.0006 || g.Phase == 0) {
						t.Errorf("%d %v %v: phase differs by %f m", x.msg, obs[i].Sat, want.Code, dl)
					}
					if x.has&s != 0 && math.Abs(g.SNRdB()-want.SNRdB()) > 0.5 {
						t.Errorf("%d %v %v: signal strength %f", x.msg, obs[i].Sat, want.Code, g.SNRdB())
					}
					if x.has&d != 0 && math.Abs(float64(g.Doppler-want.Doppler)) > 0.01 {
						t.Errorf("%d %v %v: Doppler %f, want %f", x.msg, obs[i].Sat, want.Code, g.Doppler, want.Doppler)
					}
					if k > 0 && x.has&p != 0 && g.LLI&gnss.LLISlip != 0 {
						t.Errorf("%d %v %v: unexpected slip in continuous phase", x.msg, obs[i].Sat, want.Code)
					}
				}
			}
		}
	}
}

// 衛星と信号の組が64個を超えると分け、最後のほかは続きがあることを知らせる。
func TestMSMSplit(t *testing.T) {
	for _, n := range []int{0, 16, 17, 35} { // 4信号なので、16衛星でちょうど64個
		var obs []gnss.Observation
		for i := range n {
			obs = append(obs, observe(t, start, gnss.NewSat(gnss.Galileo, i+1).String(), "1C 5Q 7Q 6C"))
		}
		for form := 1; form <= 7; form++ {
			b := New(1).AppendObservations(nil, 1090+form, start, obs, false)
			dec := rtcm.New(decode.Options{Time: start})
			ev := feed(dec, b)
			count := 0
			for len(b) > 0 {
				size := int(b[1]&3)<<8 | int(b[2]) + 6
				r := bits.Reader{Buf: b, Pos: 24 + 54}
				if last := size == len(b); r.Int(1) != flag(!last) {
					t.Errorf("MSM%d with %d satellites: wrong multiple message bit in part %d", form, n, count+1)
				}
				b = b[size:]
				count++
			}
			if want := max(1, (n+15)/16); count != want {
				t.Errorf("MSM%d with %d satellites: split into %d, want %d", form, n, count, want)
			}
			if n == 0 || form < 4 {
				continue
			}
			if got := dec.Observations(); ev[len(ev)-1] != decode.Observation || len(got) != n {
				t.Fatalf("MSM%d: got %d satellites", form, len(got))
			}
			for _, o := range dec.Observations() {
				if s := find(&o, gnss.ParseCode("6C")); s.Range == 0 {
					t.Errorf("MSM%d %v: last signal is missing", form, o.Sat)
				}
			}
		}
	}
}

// 位相だけが無い信号は、値なしとして送る。途切れた位相は、追尾時間が 0 に戻る。
func TestMissingPhaseAndSlip(t *testing.T) {
	for _, msg := range []int{1004, 1074, 1077} {
		e, dec := New(1), rtcm.New(decode.Options{Time: start})
		for k := range 6 {
			tm := start.Add(float64(k))
			o := observe(t, tm, "G05", "1C 2W")
			if k == 2 {
				o.Signal[0].Phase = 0
			}
			if k == 4 {
				o.Signal[0].LLI = gnss.LLISlip
				o.Signal[0].Phase += 1234
			}
			feed(dec, e.AppendObservations(nil, msg, tm, []gnss.Observation{o}, false))
			g := dec.Observations()[0]
			s1, s2 := find(&g, o.Signal[0].Code), find(&g, o.Signal[1].Code)
			if (s1.Phase == 0) != (k == 2) || s1.Range == 0 || s2.Phase == 0 {
				t.Errorf("%d, epoch %d: %+v %+v", msg, k, s1, s2)
			}
			// 位相が無かったあとは、途切れたとみなしてもよい。
			if k > 0 && k != 2 && k != 3 && (s1.LLI&gnss.LLISlip != 0) != (k == 4) || k > 0 && s2.LLI&gnss.LLISlip != 0 {
				t.Errorf("%d, epoch %d: slip flags %d %d", msg, k, s1.LLI, s2.LLI)
			}
		}
	}
}

// 1001〜1012 の位相は、擬似距離との差がどの値でも20ビットに入る。
func TestLegacyPhaseRange(t *testing.T) {
	lam := coord.C / gnss.FreqL2
	for n := -3000.0; n <= 3000; n += 7.3 {
		v := legacyPhase(2.2e7/lam+n, 2.2e7, lam)
		if v <= -1<<19 || v >= 1<<19 || math.Abs(math.Remainder(float64(v)*0.0005-n*lam, 1500*lam)) > 0.0003 {
			t.Errorf("difference of %v cycles encoded as %d", n, v)
		}
	}
}

// GLONASS の周波数チャンネルが分からない衛星は、1009〜1012 に含めず、MSM では擬似距離だけを送る。
func TestUnknownChannel(t *testing.T) {
	obs := []gnss.Observation{observe(t, start, "R05", "1C 2C")}
	dec := rtcm.New(decode.Options{Time: start})
	feed(dec, New(1).AppendObservations(nil, 1012, start, obs, false))
	if n := len(dec.Observations()); n != 0 {
		t.Errorf("1012 has %d satellites", n)
	}
	b := New(1).AppendObservations(nil, 1087, start, obs, false)
	r := bits.Reader{Buf: b, Pos: 24 + 73 + 64 + 32 + 2 + 8}
	if v := r.Int(4); v != 15 {
		t.Errorf("channel %d", v)
	}
}

func TestEphemerisRoundTrip(t *testing.T) {
	near := func(a, b, unit float64) bool { return math.Abs(a-b) <= unit/2*1.001 }
	for _, x := range []struct {
		msg int
		id  string
		typ int
	}{{1019, "G07", 0}, {1044, "J03", 0}, {1045, "E11", 1}, {1046, "E11", 0}, {1042, "C23", 0}, {63, "C23", 0}, {1041, "I04", 0}} {
		week, _ := start.GPS()
		toes := 259200.0
		toe := start
		if x.id[0] == 'C' {
			week, toe = week-1356, gtime.BDTToGPS(start)
		}
		e := navstore.Ephemeris{Sat: parseSat(t, x.id), Type: x.typ, IODE: 17, IODC: 17, SVA: 2, Week: week, Toe: toe, Toc: toe, Toes: toes, A: 2.656e7, E: 0.0123, I0: 0.96,
			OMG0: -2.1, Omega: 1.2, M0: 0.7, DeltaN: 4.5e-9, OMGDot: -8e-9, IDot: 3e-10, Crc: 210.5, Crs: -44.25, Cuc: -2e-6, Cus: 7e-6, Cic: 1e-7, Cis: -5e-8,
			F0: -1.2e-4, F1: 3e-12, Fit: 4, TGD: [6]float64{-5e-9}}
		dec := rtcm.New(decode.Options{Time: start, Codes: "-EPHALL"})
		b := New(1).AppendEphemeris(nil, x.msg, &e)
		if x.msg == 63 { // 仮の番号なので、解読しない。1042 と本文が同じ
			c := New(1).AppendEphemeris(nil, 1042, &e)
			if len(b) < 10 || string(b[5:len(b)-3]) != string(c[5:len(c)-3]) {
				t.Error("bodies of 63 and 1042 differ")
			}
			continue
		}
		if ev := feed(dec, b); !reflect.DeepEqual(ev, []decode.Event{decode.Ephemeris}) {
			t.Fatalf("%d: decoded events %v", x.msg, ev)
		}
		g, _ := dec.Ephemeris()
		if g.Sat != e.Sat || g.Type != e.Type || g.IODE != e.IODE || g.SVA != e.SVA || g.SVH != 0 || g.Week != e.Week || g.Toe.Sub(toe) != 0 || g.Toc.Sub(toe) != 0 {
			t.Errorf("%d: %+v", x.msg, g)
		}
		for _, v := range [][3]float64{{g.A, e.A, 2e-2}, {g.E, e.E, 1.2e-10}, {g.I0, e.I0, 1.5e-9}, {g.OMG0, e.OMG0, 1.5e-9}, {g.Omega, e.Omega, 1.5e-9}, {g.M0, e.M0, 1.5e-9},
			{g.DeltaN, e.DeltaN, 1.5e-12}, {g.OMGDot, e.OMGDot, 1.5e-12}, {g.IDot, e.IDot, 3.6e-13}, {g.Crc, e.Crc, 0.07}, {g.Crs, e.Crs, 0.07}, {g.Cuc, e.Cuc, 4e-9},
			{g.Cus, e.Cus, 4e-9}, {g.Cic, e.Cic, 4e-9}, {g.Cis, e.Cis, 4e-9}, {g.F0, e.F0, 5e-10}, {g.F1, e.F1, 1.2e-13}, {g.TGD[0], e.TGD[0], 5e-10}} {
			if !near(v[0], v[1], v[2]) {
				t.Errorf("%d: %g, want %g", x.msg, v[0], v[1])
			}
		}
	}
	// Galileo は、F/NAV と I/NAV で番号が違う。ほかの系の番号では送れない。
	e := navstore.Ephemeris{Sat: parseSat(t, "E01"), Type: 1}
	if b := New(1).AppendEphemeris(nil, 1046, &e); b != nil || !EphemerisMessage(1045, &e) || EphemerisMessage(1019, &e) {
		t.Error("wrong message number for the ephemeris")
	}
}

func TestGLOEphemerisRoundTrip(t *testing.T) {
	g := navstore.GLOEphemeris{Sat: parseSat(t, "R07"), FCN: -3, Toe: gtime.UTCToGPS(start.Add(900)), Tof: gtime.UTCToGPS(start.Add(630)), IODE: 13, Age: 2, SVA: 3,
		Pos: [3]float64{1.1e7, -2.2e7, 5.5e6}, Vel: [3]float64{1200, -700, 3100}, Acc: [3]float64{-1e-6, 0, 2e-6}, TauN: -5e-5, GammaN: 2e-12, DTauN: 3e-9}
	dec := rtcm.New(decode.Options{Time: start, Codes: "-EPHALL"})
	if ev := feed(dec, New(1).AppendGLOEphemeris(nil, &g)); !reflect.DeepEqual(ev, []decode.Event{decode.Ephemeris}) {
		t.Fatal(ev)
	}
	_, got := dec.Ephemeris()
	if got.Sat != g.Sat || got.FCN != g.FCN || got.SVH != 0 || math.Abs(got.Toe.Sub(g.Toe)) > 1e-6 || math.Abs(got.Tof.Sub(g.Tof)) > 1e-6 ||
		math.Abs(got.TauN-g.TauN) > 5e-10 || math.Abs(got.GammaN-g.GammaN) > 5e-13 || got.Age != g.Age {
		t.Errorf("%+v\n%+v", got, g)
	}
	for i := range 3 {
		if math.Abs(got.Pos[i]-g.Pos[i]) > 0.25 || math.Abs(got.Vel[i]-g.Vel[i]) > 0.0005 || math.Abs(got.Acc[i]-g.Acc[i]) > 5e-7 {
			t.Errorf("component %d: %v %v %v", i, got.Pos[i], got.Vel[i], got.Acc[i])
		}
	}
}

func TestStationRoundTrip(t *testing.T) {
	s := gnss.Station{Antenna: "TRM59800.00     SCIS", AntennaSerial: "51373", Receiver: "ALLOY", ReceiverVersion: "6.20", ReceiverSerial: "R40", AntennaSetup: 3,
		Pos: coord.ECEF{-3957234.56785, 3310201.12341, 3737911.00009}, Height: 1.2345, GLOBias: [4]float64{1.2, -3.4, 0, 700}, GLOAligned: true}
	dec := rtcm.New(decode.Options{Time: start})
	e := New(12)
	for _, msg := range []int{1006, 1033, 1230} {
		b := e.AppendStation(nil, msg, &s)
		if ev := feed(dec, append(b, b...)); ev[len(ev)-1] != decode.Station && msg != 1230 {
			t.Errorf("%d: %v", msg, ev)
		}
	}
	g := dec.Station()
	for i := range 3 {
		if math.Abs(g.Pos[i]-s.Pos[i]) > 0.0000501 {
			t.Errorf("position %.5f, want %.5f", g.Pos[i], s.Pos[i])
		}
	}
	if g.Antenna != s.Antenna || g.AntennaSerial != s.AntennaSerial || g.Receiver != s.Receiver || g.ReceiverVersion != s.ReceiverVersion ||
		g.ReceiverSerial != s.ReceiverSerial || g.AntennaSetup != 3 || math.Abs(g.Height-s.Height) > 1e-4 || !g.GLOAligned {
		t.Errorf("%+v", g)
	}
	if b := g.GLOBias; math.Abs(b[0]-1.2) > 0.01 || math.Abs(b[1]+3.4) > 0.01 || b[3] != 0 { // 範囲を超える値は、値なし
		t.Errorf("GLONASS bias %v", b)
	}
	// 長い名前は31文字までにする。
	s.Antenna = strings.Repeat("A", 40)
	if b := e.AppendStation(nil, 1007, &s); b[3+3] != 31 {
		t.Errorf("length %d", b[6])
	}
}

func TestSchedule(t *testing.T) {
	b := New(1).AppendSchedule(nil, start, []Schedule{{1077, 1}, {1019, 0.5}})
	r := bits.Reader{Buf: b, Pos: 24}
	want := []int{1013, 0, 61256, 86382, 2, 18, 1077, 1, 10, 1019, 1, 5} // UTC は GPS 時刻より18秒遅れる
	for i, n := range []int{12, 12, 16, 17, 5, 8, 12, 1, 16, 12, 1, 16} {
		if v := r.Int(n); v != want[i] {
			t.Errorf("field %d: %d, want %d", i, v, want[i])
		}
	}
}

func TestKindOf(t *testing.T) {
	for msg, want := range map[int]Kind{1000: Unsupported, 1004: Observation, 1019: Ephemeris, 1005: Station, 1070: Unsupported, 1071: Observation, 1078: Unsupported,
		1137: Observation, 1141: Unsupported, 1057: Unsupported} {
		if k := KindOf(msg); k != want {
			t.Errorf("kind of %d: %d, want %d", msg, k, want)
		}
	}
	if b := New(1).AppendObservations(nil, 1005, start, nil, false); b != nil {
		t.Error("encoded a message that is not an observation")
	}
}
