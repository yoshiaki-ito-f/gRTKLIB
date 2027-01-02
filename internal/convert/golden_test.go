package convert

import (
	"bytes"
	"math"
	"os"
	"path/filepath"
	"strconv"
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
)

func number(msg []byte) int { return int(msg[3])<<4 | int(msg[4])>>4 }

// split は、メッセージごとに分ける。
func split(b []byte) (list [][]byte) {
	for len(b) > 0 {
		n := int(b[1]&3)<<8 | int(b[2]) + 6
		list, b = append(list, b[:n]), b[n:]
	}
	return list
}

// dropRepeated は、間隔を決めて送る暦のうち、同じ衛星が続くものを除く。EX は、暦のある衛星が1つだけだと、
// 1度しか送らない。
func dropRepeated(list [][]byte) (out [][]byte) {
	last := map[int]int{}
	for _, b := range list {
		if n := number(b); n != 1013 && (n == 1020 || n >= 1019 && n <= 1046 && n != 1033) {
			sat := int(b[4]&15)<<2 | int(b[5])>>6
			if n == 1044 {
				sat = int(b[4] & 15)
			}
			if last[n] == sat {
				continue
			}
			last[n] = sat
		}
		out = append(out, b)
	}
	return out
}

func TestGolden(t *testing.T) {
	dir, data := os.Getenv("RTKLIB_EX_GOLDEN"), os.Getenv("MALIB_DATA")
	table, err := os.ReadFile(filepath.Join(dir, "convert.txt"))
	if dir == "" || data == "" || err != nil {
		t.Skip("RTKLIB EX のX")
	}
	for line := range strings.Lines(string(table)) {
		f := strings.Fields(line)
		if len(f) != 6 || f[0] == "#" {
			continue
		}
		t.Run(f[0], func(t *testing.T) {
			in, err := os.ReadFile(filepath.Join(data, f[2]))
			if err != nil {
				t.Fatal(err)
			}
			golden, err := os.ReadFile(filepath.Join(dir, "convert-"+f[0]+".rtcm3"))
			if err != nil {
				t.Fatal(err)
			}
			list, err := ParseMessages(f[5])
			if err != nil {
				t.Fatal(err)
			}
			size, _ := strconv.Atoi(f[3])
			station, _ := strconv.Atoi(f[4])
			var out bytes.Buffer
			o := Options{Format: config.InputRTCM3, Time: gtime.Date(2026, 8, 5, 0, 0, 0), StationID: station, Virtual: true,
				Station: gnss.Station{Antenna: "TRM59800.00     SCIS", AntennaSerial: "51373", AntennaSetup: 3, Receiver: "ALLOY", ReceiverVersion: "6.20",
					ReceiverSerial: "R40", Pos: coord.ECEF{-3957234.567775, 3310201.123425, 3737911.000025}},
				Write: func(_ int, b []byte) { out.Write(b) }, Warn: t.Logf}
			if f[1] == "binex" {
				o.Format = config.InputBINEX
			}
			New(o, [][]Message{list}).Feed(in[:min(size, len(in))], 0)
			got, want := split(out.Bytes()), split(golden)
			seen := map[string]bool{}
			if strings.Contains(f[5], "1019(") {
				got = dropRepeated(got)
			}
			kept := want[:0]
			// EX は、Galileo の I/NAV と F/NAV の片方が届くと、もう片方も送り直す。
			for _, b := range want {
				if n := number(b); n != 1045 && n != 1046 || !seen[string(b)] || len(kept) < len(got) && bytes.Equal(got[len(kept)], b) {
					kept = append(kept, b)
				}
				seen[string(b)] = true
			}
			want = kept
			c := newComparison()
			same := 0
			for i := range min(len(got), len(want)) {
				n := number(got[i])
				if n != number(want[i]) {
					t.Fatalf("message %d is %d, want %d", i, n, number(want[i]))
				}
				if rtcm3.KindOf(n) == rtcm3.Observation {
					c.observation(t, i, got[i], want[i])
				}
				if bytes.Equal(got[i], want[i]) {
					same++
				} else if rtcm3.KindOf(n) != rtcm3.Observation && !expected(n, got[i], want[i]) {
					t.Errorf("message %d (%d) differs\n got %x\nwant %x", i, n, got[i], want[i])
				}
			}
			if len(got) != len(want) {
				t.Errorf("%d messages, want %d", len(got), len(want))
			}
			t.Logf("%d messages, %d identical; %d signals, %d without phase, %d phases added, %d slips added, %d slips removed", len(got), same, c.signals, c.noPhase, c.morePhase, c.added, c.removed)
			// EX は、位相だけが無い信号に、正しくない位相を書く。また、観測の欄が変わった信号を、途切れたとみなす。
			if c.signals == 0 || c.noPhase*200 > c.signals || c.removed*1000 > c.signals {
				t.Error("too many differences in signals")
			}
		})
	}
}

// expected は、観測以外のメッセージの違いが、EX の不具合か、意図したものかを返す。
func expected(n int, got, want []byte) bool {
	switch n {
	case 1020: // EX は、ln に別のビットを書く
		for k := range len(got) - 3 {
			if d := got[k] ^ want[k]; d != 0 && (k != lnByte || d != lnBit) {
				return false
			}
		}
		return true
	case 1005, 1006: // EX は、入力に位置が無いと 0 を送り、0.1 mm 未満を切り捨てる
		a, b := position(got), position(want)
		for i := range a {
			if b != [3]int{} && (a[i]-b[i] > 1 || a[i]-b[i] < -1) {
				return false
			}
		}
		return true
	case 1008, 1033: // EX は、入力に名前が無いと、空のまま送る
		return want[6] == 0
	}
	return false
}

// lnByte と lnBit は、1020 の ln の位置。
const lnByte, lnBit = 31, 2

func position(b []byte) (v [3]int) {
	r := bits.Reader{Buf: b, Pos: 24 + 12 + 12 + 6 + 4}
	for i := range v {
		v[i] = int(r.S(38))
		r.Skip(2)
	}
	return v
}

// comparison は、Go と EX のメッセージを解読して、観測を比べる。
type comparison struct {
	dec                              [2]*rtcmin.Decoder
	signals, noPhase, added, removed int
	morePhase                        int // EX に無い位相
}

func newComparison() *comparison {
	o := decode.Options{Time: gtime.Date(2026, 8, 5, 0, 0, 0)}
	return &comparison{dec: [2]*rtcmin.Decoder{rtcmin.New(o), rtcmin.New(o)}}
}

// observation は、EX の信号がすべてあり、値が刻みの範囲で一致することを確かめる。位相は整数波長だけ
// ずれてよい。観測の欄の順が違うと、概略値と端数の分け方と、位相から引く波長の数が変わるためである。
func (c *comparison) observation(t *testing.T, i int, got, want []byte) {
	var done [2]bool
	for k, b := range [2][]byte{got, want} {
		for _, v := range b {
			done[k] = c.dec[k].Byte(v) == decode.Observation || done[k]
		}
	}
	if done[0] != done[1] {
		t.Fatalf("message %d: end of epoch %v, want %v", i, done[0], done[1])
	}
	if !done[0] {
		return
	}
	a, b := c.dec[0].Observations(), c.dec[1].Observations()
	if len(a) != len(b) {
		t.Fatalf("message %d: %d satellites, want %d", i, len(a), len(b))
	}
	for k := range b {
		if a[k].Sat != b[k].Sat || a[k].Time != b[k].Time {
			t.Fatalf("message %d: %v %v, want %v %v", i, a[k].Sat, a[k].Time, b[k].Sat, b[k].Time)
		}
		for j := range b[k].Signal {
			x, y := &a[k].Signal[j], &b[k].Signal[j]
			if y.Code == 0 {
				continue
			}
			c.signals++
			// BINEX に周波数チャンネルの無い GLONASS の衛星は、Go では暦の値を使って位相を求める。EX では位相が無い。
			if x.Phase != 0 && y.Phase == 0 && b[k].Sat.System() == gnss.GLONASS {
				c.morePhase++
				y.Phase = x.Phase
			}
			if x.Code != y.Code || x.SNR != y.SNR || math.Abs(x.Range-y.Range) > 0.001 || math.Abs(float64(x.Doppler-y.Doppler)) > 0.003 ||
				x.Phase != 0 && math.Abs(math.Remainder(x.Phase-y.Phase, 1)) > 0.006 {
				t.Errorf("message %d %v: %+v, want %+v", i, b[k].Sat, *x, *y)
			}
			if x.Phase == 0 && y.Phase != 0 {
				c.noPhase++
			}
			if s := x.LLI & gnss.LLISlip; s > y.LLI&gnss.LLISlip {
				c.added++
			} else if s < y.LLI&gnss.LLISlip {
				c.removed++
			}
		}
	}
}
