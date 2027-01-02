package convert

import (
	"fmt"
	"reflect"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	rtcmin "github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/encode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

var start = gtime.Date(2026, 8, 5, 0, 0, 0)

func TestParseMessages(t *testing.T) {
	got, err := ParseMessages("1077, 1005(10),1019( 0.5 ),")
	if want := []Message{{Message: 1077}, {Message: 1005, Interval: 10}, {Message: 1019, Interval: 0.5}}; err != nil || !reflect.DeepEqual(got, want) {
		t.Errorf("%v %v", got, err)
	}
	for _, s := range []string{"", ",", "x", "1077(", "1077(1", "1077(-1)", "1077(1)x", "1077(NaN)", "1057", "1078", strings.Repeat("1077,", 32)} {
		if _, err := ParseMessages(s); err == nil {
			t.Errorf("no error for %q", s)
		}
	}
}

// epoch は、時刻 start+sec の G05 の観測を、MSM7 にする。
func epoch(e *rtcm3.Encoder, sec float64, lli gnss.LLI) []byte {
	o := gnss.Observation{Time: start.Add(sec), Sat: gnss.NewSat(gnss.GPS, 5)}
	o.Signal[0] = gnss.Signal{Code: gnss.ParseCode("1C"), Range: 2.2e7, Phase: 1.1e8, SNR: 40000, LLI: lli}
	return e.AppendObservations(nil, 1077, o.Time, []gnss.Observation{o}, false)
}

func ephemeris(sys gnss.System, prn int) []byte {
	e := navstore.Ephemeris{Sat: gnss.NewSat(sys, prn), Week: 2430, Toe: start, Toc: start, Toes: 259200, A: 2.656e7, Fit: 4}
	return rtcm3.New(0).AppendEphemeris(nil, 1019, &e)
}

// run は、list を出力する Converter と、送ったメッセージの記録を返す。
func run(t *testing.T, o Options, list string) (*Converter, *[][]byte, *[]string) {
	m, err := ParseMessages(list)
	if err != nil {
		t.Fatal(err)
	}
	var sent [][]byte
	var warnings []string
	o.Format, o.Time = config.InputRTCM3, start
	o.Write = func(_ int, b []byte) { sent = append(sent, append([]byte(nil), b...)) }
	o.Warn = func(format string, a ...any) { warnings = append(warnings, fmt.Sprintf(format, a...)) }
	return New(o, [][]Message{m}), &sent, &warnings
}

func numbers(list [][]byte) (n []int) {
	for _, b := range list {
		n = append(n, number(b))
	}
	return n
}

// 間引いて送らなかった時刻に途切れた位相は、次に送るメッセージで途切れたと知らせる。
func TestDecimatedSlip(t *testing.T) {
	c, sent, _ := run(t, Options{Virtual: true}, "1077(10)")
	e := rtcm3.New(1)
	for i := range 41 {
		var lli gnss.LLI
		if i == 25 {
			lli = gnss.LLISlip
		}
		c.Feed(epoch(e, float64(i), lli), 0)
	}
	if len(*sent) != 5 {
		t.Fatalf("%d messages", len(*sent))
	}
	d := rtcmin.New(decode.Options{Time: start})
	for i, b := range *sent {
		for _, v := range b {
			d.Byte(v)
		}
		if slip := d.Observations()[0].Signal[0].LLI&gnss.LLISlip != 0; i > 0 && slip != (i == 3) {
			t.Errorf("slip at %d s: %v", i*10, slip)
		}
	}
}

// 暦は、間隔の指定が無ければ届くたびに、あれば1衛星ずつ順に送る。1衛星だけでも、繰り返し送る。
func TestEphemeris(t *testing.T) {
	c, sent, _ := run(t, Options{}, "1019")
	c.Feed(append(ephemeris(gnss.GPS, 3), ephemeris(gnss.GPS, 3)...), 0)
	if n := numbers(*sent); !reflect.DeepEqual(n, []int{1019, 1019}) {
		t.Errorf("%v", n)
	}
	c, sent, _ = run(t, Options{}, "1019(2)")
	c.Feed(ephemeris(gnss.GPS, 31), 0)
	for tick := range 9 {
		if tick == 5 {
			c.Feed(ephemeris(gnss.GPS, 4), 5)
		}
		c.Cycle(float64(tick))
	}
	var prn []int
	for _, b := range *sent {
		r := bits.Reader{Buf: b, Pos: 36}
		prn = append(prn, r.Int(6))
	}
	if !reflect.DeepEqual(prn, []int{31, 31, 4, 31}) {
		t.Errorf("%v", prn)
	}
}

// 観測点の情報は、StationID を指定すれば引数の値を、しなければ入力の値を優先し、無い項目を補う。
func TestStation(t *testing.T) {
	arg := gnss.Station{Pos: coord.ECEF{1e6, 2e6, 3e6}, Receiver: "ARG"}
	input := gnss.Station{Pos: coord.ECEF{-4e6, 3e6, 4e6}, Antenna: "ANT", Receiver: "INPUT"}
	in := rtcm3.New(9).AppendStation(nil, 1005, &input)
	in = append(in, rtcm3.New(9).AppendStation(nil, 1033, &input)...)
	for _, x := range []struct {
		o        Options
		id       int
		x        float64
		receiver string
	}{{Options{Station: arg}, 9, -4e6, "INPUT"}, {Options{Station: arg, StationID: 5}, 5, 1e6, "ARG"}} {
		c, sent, _ := run(t, x.o, "1005,1033(10)")
		c.Feed(in, 0)
		c.Cycle(9.9)
		c.Cycle(10)
		c.Cycle(30)
		if n := numbers(*sent); !reflect.DeepEqual(n, []int{1033, 1005, 1033}) {
			t.Fatalf("%v", n)
		}
		d := rtcmin.New(decode.Options{Time: start})
		for _, b := range *sent {
			for _, v := range b {
				d.Byte(v)
			}
		}
		if s := d.Station(); d.StationID() != x.id || s.Pos[0] != x.x || s.Receiver != x.receiver || s.Antenna != "ANT" {
			t.Errorf("%d %+v", d.StationID(), s)
		}
	}
	// 分からない項目は送らず、1度だけ知らせる。
	c, sent, warnings := run(t, Options{}, "1005(1),1008(1),1033(1),1230(1),1013(1)")
	for i := range 4 {
		c.Cycle(float64(i))
	}
	if !reflect.DeepEqual(numbers(*sent), []int{1013, 1013, 1013}) || len(*warnings) != 4 || !strings.Contains((*warnings)[0], "output1: message 1005 is not sent until its content is known: position") {
		t.Errorf("%v %q", numbers(*sent), *warnings)
	}
}

// Virtual では、渡した時間ではなく、観測の時刻で定期のメッセージを送る。時刻が戻っても続ける。
func TestVirtual(t *testing.T) {
	c, sent, _ := run(t, Options{Virtual: true, Station: gnss.Station{Pos: coord.ECEF{1e6, 2e6, 3e6}}}, "1005(10)")
	e := rtcm3.New(1)
	for _, sec := range []float64{0, 5, 10, 15, 3, 12, 13} {
		c.Feed(epoch(e, sec, 0), 1e6)
	}
	if len(*sent) != 2 {
		t.Errorf("%d messages", len(*sent))
	}
}

// panicking は、解読器の中の誤りの代わり。
type panicking struct{ decoder }

func (panicking) Byte(byte) decode.Event { panic("test") }

func TestRecover(t *testing.T) {
	c, sent, warnings := run(t, Options{}, "1077")
	c.dec = panicking{c.dec}
	c.Feed(append([]byte{0}, epoch(rtcm3.New(1), 0, 0)...), 0)
	if len(*sent) != 1 || len(*warnings) != 1 {
		t.Errorf("%d messages, warnings %q", len(*sent), *warnings)
	}
}
