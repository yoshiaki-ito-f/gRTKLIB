package rtcm3

import (
	"bufio"
	"encoding/hex"
	"encoding/json"
	"math"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// record は、正解データの1件。Out は、Msg の順に作ったメッセージ(16進)。MSM は1つの番号でいくつかに
// 分かれることがある。
type record struct {
	In struct {
		Kind    string
		Station int
		Time    golden.Time
		Msg     []int

		Reset bool // ここから、前の観測とつながらない
		Obs   []struct {
			Sat    string
			FCN    int // +8。0 は不明
			Time   golden.Time
			Signal [][6]string // コード、LLI、信号強度、位相、擬似距離、ドップラー
		}

		Sat             string
		Set             int
		Int             []int
		Toc, Toe, Tof   golden.Time
		Pos, Vel, Acc   golden.Fs
		Value, Bias     golden.Fs
		Antenna         string
		AntennaSerial   string
		Receiver        string
		Version, Serial string
		List            [][2]string
	}
	Out []string
}

func at(t golden.Time) gtime.Time { return gtime.Time{Sec: t.Time, Frac: float64(t.Sec)} }

func number(t *testing.T, s string) float64 {
	v, err := strconv.ParseFloat(s, 64)
	if err != nil {
		t.Fatal(err)
	}
	return v
}

func parseSat(t *testing.T, id string) gnss.Sat {
	s, err := gnss.ParseSat(id)
	if err != nil {
		t.Fatal(err)
	}
	return s
}

func encode(t *testing.T, e *Encoder, r *record) (b []byte) {
	in := &r.In
	e.StationID = in.Station
	switch in.Kind {
	case "obs":
		if in.Reset {
			*e = *New(in.Station)
		}
		obs := make([]gnss.Observation, len(in.Obs))
		for i, o := range in.Obs {
			obs[i] = gnss.Observation{Time: at(o.Time), Sat: parseSat(t, o.Sat)}
			if e.channels[obs[i].Sat] = 0; o.FCN != 0 {
				e.SetGLOChannel(obs[i].Sat, o.FCN-8)
			}
			for j, s := range o.Signal {
				if s[0] == "8I" {
					s[0] = "8L"
				}
				c := gnss.ParseCode(s[0])
				if c == 0 && s[0] != "" {
					t.Fatalf("unknown signal %s", s[0])
				}
				obs[i].Signal[j] = gnss.Signal{Code: c, LLI: gnss.LLI(number(t, s[1])), SNR: uint16(number(t, s[2])*1000 + 0.5),
					Phase: number(t, s[3]), Range: number(t, s[4]), Doppler: float32(number(t, s[5]))}
			}
		}
		for i, m := range in.Msg {
			b = e.AppendObservations(b, m, at(in.Time), obs, i < len(in.Msg)-1)
		}
	case "eph":
		v := in.Value.Slice()
		h := navstore.Ephemeris{Sat: parseSat(t, in.Sat), Type: in.Set, IODE: in.Int[0], IODC: in.Int[1], SVA: in.Int[2], SVH: in.Int[3], Week: in.Int[4],
			Code: in.Int[5], Flag: in.Int[6], Toc: at(in.Toc), A: v[0], E: v[1], I0: v[2], OMG0: v[3], Omega: v[4], M0: v[5], DeltaN: v[6], OMGDot: v[7],
			IDot: v[8], Crc: v[9], Crs: v[10], Cuc: v[11], Cus: v[12], Cic: v[13], Cis: v[14], Toes: v[15], Fit: v[16], F0: v[17], F1: v[18], F2: v[19],
			TGD: [6]float64{v[20], v[21]}}
		for _, m := range in.Msg {
			b = e.AppendEphemeris(b, m, &h)
		}
	case "glo":
		v := in.Value.Slice()
		g := navstore.GLOEphemeris{Sat: parseSat(t, in.Sat), IODE: in.Int[0], FCN: in.Int[1], SVH: in.Int[2], Flags: in.Int[3], SVA: in.Int[4], Age: in.Int[5],
			Toe: at(in.Toe), Tof: at(in.Tof), Pos: in.Pos.V3(), Vel: in.Vel.V3(), Acc: in.Acc.V3(), TauN: v[0], GammaN: v[1], DTauN: v[2]}
		g.SVH = g.SVH&7 | g.SVH>>2&1<<3 // EX は、ln に Cn の有無を書く
		b = e.AppendGLOEphemeris(b, &g)
	case "sta":
		s := gnss.Station{Antenna: in.Antenna, AntennaSerial: in.AntennaSerial, Receiver: in.Receiver, ReceiverVersion: in.Version, ReceiverSerial: in.Serial,

			AntennaSetup: in.Int[0], GLOAligned: in.Int[1] != 0, Pos: in.Pos.V3(), Height: float64(in.Value[0]), GLOBias: [4]float64(in.Bias.Slice())}
		for i, v := range s.Pos { // EX は、0.1 mm 未満を切り捨てる
			s.Pos[i] = math.Floor(v/0.0001) * 0.0001
		}
		for _, m := range in.Msg {
			if m != 1013 {
				b = e.AppendStation(b, m, &s)
				continue
			}
			var list []Schedule
			for _, x := range in.List {
				list = append(list, Schedule{int(number(t, x[0])), number(t, x[1])})
			}
			b = e.AppendSchedule(b, at(in.Time), list)
		}
	default:
		t.Fatalf("unknown record kind %s", in.Kind)
	}
	return b
}

// normalize は、位相の無い信号の追尾時間を 0 にして、16進で返す。EX は、無い信号にも、前の信号の続きの
// 追尾時間を書く。
func normalize(t *testing.T, b []byte) string {
	if n := len(b) - 3; bits.CRC24Q(b) != 0 || n != int(b[1]&3)<<8|int(b[2])+3 {
		t.Fatalf("corrupted message %x", b)
	}
	r := bits.Reader{Buf: b, Pos: 24}
	msg := r.Int(12)
	if msg < 1001 || msg > 1012 || msg >= 1005 && msg <= 1008 {
		return hex.EncodeToString(b)
	}
	b = append([]byte(nil), b[:len(b)-3]...)
	r.Skip(12 + 31)
	first, extra, form := 6+1+24, 8+8, msg-1000
	if msg > 1008 {
		r.Skip(-3)
		first, extra, form = 6+1+5+25, 7+8, form-8
	}
	sats := r.Int(5)
	r.Skip(4)
	signal := func() {
		if r.S(20) == -1<<19 {
			for i := r.Pos; i < r.Pos+7; i++ {
				b[i>>3] &^= 0x80 >> (i & 7)
			}
		}
		r.Skip(7)
	}
	for range sats {
		r.Skip(first)
		signal()
		if form%2 == 0 {
			r.Skip(extra)
		}
		if form > 2 {
			r.Skip(2 + 14)
			signal()
		}
		if form == 4 {
			r.Skip(8)
		}
	}
	return hex.EncodeToString(b)
}

// slots は、衛星ごとの、観測の欄の番号と信号の対応。EX は追尾の状態を欄の番号ごとに持つので、続いている
// 信号の欄が変わると、次に追尾が途切れるまで、追尾時間と位相が Go と違う。
type slots map[string]*[7]slot

type slot struct {
	code  string
	moved bool
}

func (m slots) update(r *record) {
	if r.In.Kind != "obs" {
		return
	}
	if r.In.Reset {
		clear(m)
	}
	for _, o := range r.In.Obs {
		now := m[o.Sat]
		if now == nil {
			now = new([7]slot)
			m[o.Sat] = now
		}
		last := *now
		for i, s := range o.Signal {
			if s[0] == "" {
				continue
			}
			x := &now[i]
			for j := range last {
				if last[j].code != "" && (last[j].code == s[0]) != (i == j) && (i == j || last[j].code == s[0]) {
					x.moved = true
				}
			}
			x.code = s[0]
			if lli, _ := strconv.Atoi(s[1]); lli&1 != 0 {
				x.moved = false
			}
		}
	}
}

// affects は、番号 msg のメッセージに、欄の変わった信号が入るかを返す。
func (m slots) affects(msg int) bool {
	systems := ""
	switch {
	case msg >= 1001 && msg <= 1004:
		systems = "GS"
	case msg >= 1009 && msg <= 1012:
		systems = "R"
	case msg >= 1071 && msg <= 1137:
		systems = "GRESJCI"[(msg-1070)/10:][:1]
	}
	for sat, list := range m {
		for _, x := range list {
			if x.moved && strings.Contains(systems, sat[:1]) {
				return true
			}
		}
	}
	return false
}

// EX が作ったメッセージと、すべてのバイトが一致する。
func TestGolden(t *testing.T) {
	dir := os.Getenv("RTKLIB_EX_GOLDEN")
	files, _ := filepath.Glob(filepath.Join(dir, "rtcm3-*.jsonl"))
	if dir == "" || len(files) == 0 {
		t.Skip("no RTKLIB EX golden data (set RTKLIB_EX_GOLDEN to its directory)")
	}
	for _, name := range files {
		t.Run(filepath.Base(name), func(t *testing.T) {
			t.Parallel()
			f, err := os.Open(name)
			if err != nil {
				t.Fatal(err)
			}
			defer f.Close()
			e, moved := New(0), slots{}
			sc := bufio.NewScanner(f)
			sc.Buffer(nil, 64<<20)
			count, skipped, bad := 0, 0, map[int]int{}
			for line := 1; sc.Scan(); line++ {
				var r record
				if err := json.Unmarshal(sc.Bytes(), &r); err != nil {
					t.Fatal(line, err)
				}
				b := encode(t, e, &r)
				moved.update(&r)
				for _, want := range r.Out {
					if len(b) < 6 {
						t.Fatalf("line %d: too few messages", line)
					}
					n := int(b[1]&3)<<8 | int(b[2]) + 6
					num := int(b[3])<<4 | int(b[4])>>4 // メッセージの番号
					got := normalize(t, b[:n])
					b = b[n:]
					if want == "skip" || moved.affects(num) {
						skipped++
						continue
					}
					count++
					raw, err := hex.DecodeString(want)
					if err != nil {
						t.Fatal(err)
					}
					if want = normalize(t, raw); got != want {
						if bad[num] == 0 {
							t.Errorf("line %d: message %d differs\n got %s\nwant %s", line, num, got, want)
						}
						bad[num]++
					}
				}
				if len(b) > 0 {
					t.Fatalf("line %d: too many messages", line)
				}
			}
			if err := sc.Err(); err != nil {
				t.Fatal(err)
			}
			t.Logf("compared %d messages: differences %v, skipped %d", count, bad, skipped)
		})
	}
}
