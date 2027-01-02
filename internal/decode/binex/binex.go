// Package binex は BINEX の観測、放送暦、観測点の情報を解読する。
//
// 読めるのは、ビッグエンディアンで通常の検査符号の記録(同期符号 0xE2)のうち、
// 0x00(観測点の情報)、0x01-01〜07 と 0x01-14(放送暦)、0x7f-05(観測)。
package binex

import (
	"math"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const (
	syncCode = 0xE2
	maxLen   = 4097 // 同期符号から本文の終わりまでの長さの上限
	maxObs   = 96   // 1エポックの衛星の数の上限
	maxText  = 63   // 観測点の情報の文字数の上限
)

// Decoder は、1つの入力の解読状態。
type Decoder struct {
	opt  decode.Options
	time gtime.Time
	prev byte // 同期を取る前の、直前のバイト
	buf  [maxLen + 2]byte
	n    int

	obs     []gnss.Observation
	station gnss.Station

	eph      [2][gnss.MaxSat + 1]*navstore.Ephemeris // 後ろは Galileo の F/NAV
	glo      [28]*navstore.GLOEphemeris              // 添字はスロット番号
	sbas     [gnss.MaxSat + 1]*navstore.SBASEphemeris
	channel  [27]int // GLONASS の周波数チャンネル+8。0 は不明
	shared   [27]int // 他の入力の放送暦で分かった周波数チャンネル+8
	lastEph  *navstore.Ephemeris
	lastGLO  *navstore.GLOEphemeris
	lastSBAS *navstore.SBASEphemeris
}

// New は解読器を作る。
func New(opt decode.Options) *Decoder { return &Decoder{opt: opt, time: opt.Time} }

// Time は、最後に解読した記録の時刻(GPS時刻)を返す。
func (d *Decoder) Time() gtime.Time { return d.time }

// Observations は、解読した1エポックの観測を返す。次の Byte を呼ぶまで有効。
func (d *Decoder) Observations() []gnss.Observation { return d.obs }

// Ephemeris は、最後に解読した放送暦を返す。どちらか一方だけが nil でない。
// SBAS の暦なら、どちらも nil になる。
func (d *Decoder) Ephemeris() (*navstore.Ephemeris, *navstore.GLOEphemeris) {
	return d.lastEph, d.lastGLO
}

// Station は観測点の情報を返す。
func (d *Decoder) Station() *gnss.Station { return &d.station }

// GLOChannels は、観測の記録で分かった GLONASS の周波数チャンネル+8 を返す。
func (d *Decoder) GLOChannels() [27]int { return d.channel }

// SetGLOChannel は、他の入力の放送暦で分かった GLONASS 衛星の周波数チャンネルを伝える。
func (d *Decoder) SetGLOChannel(s gnss.Sat, fcn int) { d.shared[s.PRN()-1] = fcn + 8 }

func (d *Decoder) has(opt string) bool { return strings.Contains(d.opt.Codes, opt) }

// length は、BINEX の可変長の整数を読む。
func length(r *bits.Reader) int {
	v := 0
	for range 3 {
		b := r.Int(8)
		v = v<<7 | b&0x7F
		if b&0x80 == 0 {
			return v
		}
	}
	return v<<8 | r.Int(8)
}

// Byte は1バイトを加える。
func (d *Decoder) Byte(b byte) decode.Event {
	if d.n == 0 {
		prev := d.prev
		d.prev = b
		if prev != syncCode || b > 0x03 && (b < 0x7D || b > 0x7F) {
			return decode.None
		}
		d.buf[0], d.buf[1], d.n = prev, b, 2
		return decode.None
	}
	d.buf[d.n] = b
	d.n++
	if d.n < 4 {
		return decode.None
	}
	r := bits.Reader{Buf: d.buf[:max(d.n, 6)], Pos: 16}
	body := length(&r)
	n := r.Pos/8 + body // 検査符号を除いた長さ
	if n > maxLen {
		d.n, d.prev = 0, 0
		return decode.Invalid
	}
	check := 2
	if n-1 < 128 {
		check = 1
	}
	if d.n < n+check {
		return decode.None
	}
	d.n, d.prev = 0, 0
	sum := 0
	if check == 1 {
		for _, x := range d.buf[1:n] {
			sum ^= int(x)
		}
	} else {
		sum = int(bits.CRC16(d.buf[1:n]))
	}
	c := bits.Reader{Buf: d.buf[:n+check], Pos: n * 8}
	if c.Int(check*8) != sum {
		return decode.Invalid
	}
	return d.record(d.buf[1], d.buf[n-body:n])
}

func (d *Decoder) record(id byte, b []byte) decode.Event {
	r := &reader{bits.Reader{Buf: b}}
	switch id {
	case 0x00:
		return d.site(r)
	case 0x01:
		if sub := r.Int(8); sub == 0x02 {
			return d.glonass(r)
		} else if sub == 0x03 {
			return d.sbasEph(r)
		} else if _, ok := ephForms[sub]; ok {
			return d.ephemeris(r, sub)
		}
	case 0x7F:
		sub := r.Int(8)
		minute, ms := r.Unsigned(32), r.Unsigned(16)
		d.time = gtime.FromGPS(0, 0).Add(minute * 60).Add(ms * 0.001)
		if sub == 0x05 {
			return d.observation(r)
		}
	}
	return decode.None
}

// reader は、ビッグエンディアンの浮動小数点数も読む。
type reader struct{ bits.Reader }

func (r *reader) f32() float64 { return float64(math.Float32frombits(uint32(r.U(32)))) }
func (r *reader) f64() float64 { return math.Float64frombits(r.U(64)) }

// text は n バイトの文字列を読む。
func (r *reader) text(n int) string {
	b := make([]byte, 0, maxText)
	for i := range n {
		if r.Left() <= 0 {
			break
		}
		if c := byte(r.U(8)); i < maxText {
			b = append(b, c)
		}
	}
	s, _, _ := strings.Cut(string(b), "\x00")
	return s
}

// site は、観測点の情報(0x00)を読む。
func (d *Decoder) site(r *reader) decode.Event {
	minute, quarter := r.Unsigned(32), r.Unsigned(8)
	r.Skip(8) // 情報の出所
	d.time = gtime.FromGPS(0, 0).Add(minute*60 + quarter*0.25)
	ev := decode.None
	for r.Left() > 0 {
		id := length(&r.Reader)
		if r.Left() <= 0 {
			break
		}
		s := &d.station
		switch {
		case id <= 0x0C || id >= 0x0F && id <= 0x1C || id >= 0x20 && id <= 0x22 || id == 0x7F:
			v := r.text(length(&r.Reader))
			switch id {
			case 0x08:
				s.Name = v
			case 0x09:
				s.Marker = v
			case 0x17:
				s.Antenna = v
			case 0x18:
				s.AntennaSerial = v
			case 0x19:
				s.Receiver = v
			case 0x1A:
				s.ReceiverSerial = v
			case 0x1B:
				s.ReceiverVersion = v
			}
		case id == 0x1D || id == 0x1E || id == 0x1F:
			if id != 0x1F {
				r.Skip(length(&r.Reader) * 8) // 座標系の名前
			}
			x := [3]float64{r.f64(), r.f64(), r.f64()}
			switch id {
			case 0x1D: // XYZ
				s.Pos = x
			case 0x1E: // 緯度、経度、高さ
				s.Pos = coord.Geodetic{Lat: x[0] * coord.Deg, Lon: x[1] * coord.Deg, H: x[2]}.ECEF()
			case 0x1F: // アンテナの偏心。上、東、北の順
				s.DeltaECEF, s.Delta = false, [3]float64{x[1], x[2], x[0]}
			}
		default: // 長さの分からない項目なので、後ろは読めない
			return ev
		}
		ev = decode.Station
	}
	return ev
}
