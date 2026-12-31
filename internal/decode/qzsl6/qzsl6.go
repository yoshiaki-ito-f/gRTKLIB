// Package qzsl6 は、QZSS L6 信号の MADOCA-PPP の補正を解読する。
// L6E は軌道、時計、バイアス(Compact SSR)、L6D は広域電離層補正を運ぶ。
package qzsl6

import (
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const (
	// MessageLen は、誤り訂正符号を除いた L6 メッセージの長さ(バイト)。
	MessageLen = 218
	headBits   = 49
	dataBits   = 1695
	// facilityUnknown は、生成局がまだ決まっていないことを表す。
	facilityUnknown = -1
)

var preamble = [4]byte{0x1A, 0xCF, 0xFC, 0x1D}

// Decoder は、1つの入力の解読状態。
type Decoder struct {
	opt    decode.Options
	time   gtime.Time
	buf    [MessageLen]byte
	n      int
	e      compactSSR
	d      [2]iono // PRN 200 と 201
	ssr    navstore.SSRTable
	region *navstore.Region
}

// New は解読器を作る。
func New(opt decode.Options) *Decoder {
	d := &Decoder{opt: opt, time: opt.Time}
	d.e = compactSSR{time: opt.Time, facility: facilityUnknown, prn: -1, hour: -1}
	for i := range d.d {
		d.d[i] = iono{time: opt.Time, facility: facilityUnknown, hour: -1}
	}
	return d
}

// Time は、最後に解読した補正の時刻(GPS時刻)を返す。
func (d *Decoder) Time() gtime.Time { return d.time }

// SSR は、解読中の SSR の表を返す。
func (d *Decoder) SSR() *navstore.SSRTable { return &d.ssr }

// TakeRegion は、新しく届いた電離層補正を返す。無ければ nil。
func (d *Decoder) TakeRegion() *navstore.Region {
	r := d.region
	d.region = nil
	return r
}

// Byte は1バイトを加える。
func (d *Decoder) Byte(b byte) decode.Event {
	if d.n < len(preamble) && b != preamble[d.n] {
		d.n = 0
		if b != preamble[0] {
			return decode.None
		}
	}
	d.buf[d.n] = b
	if d.n++; d.n < MessageLen {
		return decode.None
	}
	d.n = 0
	return d.Message(d.buf[:])
}

// header は L6 メッセージの見出し。
type header struct {
	prn      int
	facility int // 生成局
	first    bool
	alert    bool
}

// sameStream は、生成局の番号が同じ内容を運ぶかどうかを返す。0 と 2、1 と 3 は同じ内容。
func sameStream(a, b int) bool { return a&1 == b&1 }

// Message は、先頭の同期符号を含む1つの L6 メッセージを解読する。
func (d *Decoder) Message(msg []byte) decode.Event {
	if len(msg) < MessageLen || [4]byte(msg) != preamble {
		return decode.Invalid
	}
	r := bits.Reader{Buf: msg[:MessageLen], Pos: 32}
	h := header{prn: r.Int(8)}
	vendor := r.Int(3)
	h.facility = r.Int(2)
	service := r.Int(1)
	r.Skip(1)
	h.first, h.alert = r.Bool(), r.Bool()
	if vendor != 2 { // MADOCA-PPP 以外
		return decode.Invalid
	}
	if service == 0 {
		return d.compactSSR(h, r)
	}
	return d.iono(h, r)
}

func (d *Decoder) has(opt string) bool { return strings.Contains(d.opt.Codes, opt) }

// prnOption は "-MCSSR_PRN=204" のような指定を読む。
func (d *Decoder) prnOption(name string) (int, bool) {
	_, s, ok := strings.Cut(d.opt.Codes, name)
	if !ok {
		return 0, false
	}
	_, s, _ = strings.Cut(s, "=")
	s = strings.TrimLeft(s, " ")
	i := 0
	for i < len(s) && s[i] >= '0' && s[i] <= '9' {
		i++
	}
	n, _ := strconv.Atoi(s[:i])
	return n, true
}

func (d *Decoder) adjust(t *gtime.Time, tow int) {
	if t.IsZero() {
		*t = d.opt.Now()
	}
	*t = decode.AdjustWeek(*t, float64(tow))
}

// assembler は、L6 メッセージのデータ部(1695ビット)をつなげる。
type assembler struct {
	buf    []byte
	frame  int
	frames int // そろうまでの数。0 なら先頭を待っている
}

func (a *assembler) start(frames int) {
	n := (frames*dataBits + 7) / 8
	if cap(a.buf) < n {
		a.buf = make([]byte, n)
	}
	a.buf = a.buf[:n]
	clear(a.buf)
	a.frame, a.frames = 0, frames
}

// add はデータ部を1つ加え、そろったら true を返す。
func (a *assembler) add(r bits.Reader) bool {
	pos := a.frame * dataBits
	a.frame++
	for left := dataBits; left > 0; {
		k := min(8-pos&7, left)
		a.buf[pos>>3] |= byte(r.U(k) << (8 - pos&7 - k))
		pos += k
		left -= k
	}
	if a.frame < a.frames {
		return false
	}
	a.frames = 0
	return true
}
