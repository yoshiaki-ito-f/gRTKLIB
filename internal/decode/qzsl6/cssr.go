package qzsl6

import (
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// Compact SSR のメッセージの種類。
const (
	cssrNumber    = 4073
	cssrMask      = 1
	cssrOrbit     = 2
	cssrClock     = 3
	cssrCodeBias  = 4
	cssrPhaseBias = 5
	cssrURA       = 7
)

// cssrFrames は、最初のメッセージの種類ごとの、つなげるデータ部の数。
var cssrFrames = map[int]int{cssrMask: 5, cssrClock: 3, cssrCodeBias: 5, cssrPhaseBias: 5, cssrURA: 3}

// prnRetry は、別の衛星の信号がこの回数続いたら、その衛星に切り替える。
const prnRetry = 7

// cssrSystem は、GNSS ID ごとの衛星と信号の対応。
type cssrSystem struct {
	sys     gnss.System
	prn     int        // 衛星マスクの先頭の PRN
	max     int        // 衛星マスクの有効なビット数
	signals [16]string // 空は未定義の信号
}

var cssrSystems = map[int]cssrSystem{
	0: {gnss.GPS, 1, 40, [16]string{"1C", "1P", "1W", "1S", "1L", "1X", "2S", "2L", "2X", "2P", "2W", "5I", "5Q", "5X"}},
	1: {gnss.GLONASS, 1, 24, [16]string{"1C", "1P", "2C", "2P", "4A", "4B", "4X", "6A", "6B", "6X", "3I", "3Q", "3X"}},
	2: {gnss.Galileo, 1, 37, [16]string{"1B", "1C", "1X", "5I", "5Q", "5X", "7I", "7Q", "7X", "8I", "8Q", "8X", "6B", "6C"}},
	3: {gnss.BeiDou, 1, 40, [16]string{"2I", "2Q", "2X", "6I", "6Q", "6X", "7I", "7Q", "7X"}},
	4: {gnss.QZSS, 193, 10, [16]string{"1C", "1S", "1L", "1X", "2S", "2L", "2X", "5I", "5Q", "5X", "6S", "6L", "6E", "1E"}},
	7: {gnss.BeiDou, 19, 40, [16]string{"2I", "2Q", "", "6I", "6Q", "", "7D", "7P", "7Z", "1D", "1P", "1X", "5D", "5P", "5X"}},
}

// cssrSat は、マスクで選ばれた1つの衛星。
type cssrSat struct {
	sat      gnss.Sat // 範囲外の衛星は 0
	galileo  bool
	signals  []gnss.Code // 未定義の信号は 0
	cellMask uint32      // signals の並びで、バイアスがある信号。先頭が最上位
}

// compactSSR は、L6E の解読状態。
type compactSSR struct {
	assembler
	time     gtime.Time
	facility int
	prn      int
	misses   int
	hour     int // マスクの時刻を1時間単位に切り捨てた週内の秒。負ならマスクが未着
	epoch    int // マスクの時刻の1時間の中の秒
	limit    int // マスクが有効な、1時間の中の秒
	iod      int
	sats     []cssrSat
}

// compactSSR は、L6E のデータ部を1つ加え、そろえば解読する。
func (d *Decoder) compactSSR(h header, r bits.Reader) decode.Event {
	m := &d.e
	if h.alert && !d.has("-IGNORE_MCSSR_ALERT") {
		return decode.Invalid
	}
	if prn, ok := d.prnOption("-MCSSR_PRN"); ok {
		if prn != h.prn {
			return decode.Invalid
		}
	} else {
		if m.prn != -1 && m.prn != h.prn {
			if m.misses++; m.misses < prnRetry {
				return decode.Invalid
			}
		}
		m.prn, m.misses = h.prn, 0
	}
	if h.first {
		m.frames = 0
	}
	if m.frames <= 0 {
		n := cssrFrames[int(r.Peek(12, 4))]
		if r.Peek(0, 12) != cssrNumber || n == 0 {
			return decode.Invalid
		}
		m.start(n)
	}
	if !m.add(r) {
		return decode.None
	}
	b := bits.Reader{Buf: m.buf}
	for end := m.frame * dataBits; b.Pos < end; {
		if b.U(12) != cssrNumber {
			continue
		}
		switch sub := b.Int(4); sub {
		case cssrMask:
			m.facility = h.facility
			d.cssrMask(&b)
		case cssrOrbit, cssrClock, cssrCodeBias, cssrPhaseBias, cssrURA:
			if !d.cssrMessage(sub, &b, sameStream(m.facility, h.facility)) {
				return decode.Invalid
			}
		default:
			continue
		}
		d.time = m.time
	}
	return decode.Correction
}

// cssrHead は、メッセージに共通の見出しを読む。n は時刻のビット数。
func cssrHead(b *bits.Reader, n int) (epoch int, interval float64, iod int) {
	epoch = b.Int(n)
	interval = decode.UpdateIntervals[b.U(4)]
	b.Skip(1) // 続きのメッセージの有無
	return epoch, interval, b.Int(4)
}

// cssrMask は、以後のメッセージが対象にする衛星と信号を読む。
func (d *Decoder) cssrMask(b *bits.Reader) {
	m := &d.e
	tow, interval, iod := cssrHead(b, 20)
	m.hour, m.epoch, m.iod = tow/3600*3600, tow%3600, iod
	m.limit = m.epoch + int(interval)
	d.adjust(&m.time, tow)
	m.sats = m.sats[:0]
	for n := b.Int(4); n > 0; n-- {
		id := b.Int(4)
		def, known := cssrSystems[id]
		satMask, sigMask, cell := b.U(40), uint16(b.U(16)), b.Bool()
		if known {
			satMask &^= 1<<(40-def.max) - 1
		}
		var signals []gnss.Code
		for i := range 16 {
			if sigMask&(1<<(15-i)) != 0 {
				signals = append(signals, gnss.ParseCode(def.signals[i]))
			}
		}
		for i := range 40 {
			if satMask>>(39-i)&1 == 0 {
				continue
			}
			s := cssrSat{galileo: id == 2, signals: signals, cellMask: 1<<len(signals) - 1}
			if known {
				s.sat = gnss.NewSat(def.sys, def.prn+i)
			}
			if cell {
				s.cellMask = uint32(b.U(len(signals)))
			}
			m.sats = append(m.sats, s)
		}
	}
}

// 補正の値が無いことを表す整数(ビット数ごとの最小値)。
const (
	none15 = -1 << 14
	none13 = -1 << 12
	none11 = -1 << 10
)

// cssrMessage は、マスク以外のメッセージを読む。apply が false なら、読むだけで反映しない。
// マスクが無いか、マスクと IOD が合わないか、マスクの期限が切れていれば false を返す。
func (d *Decoder) cssrMessage(sub int, b *bits.Reader, apply bool) bool {
	m := &d.e
	epoch, interval, iod := cssrHead(b, 12)
	if m.hour < 0 {
		return false
	}
	if m.epoch > epoch { // 1時間の境目をまたいだ
		epoch += 3600
	}
	if epoch >= m.limit || m.iod != iod {
		return false
	}
	d.adjust(&m.time, m.hour+epoch)
	part := map[int]int{cssrOrbit: navstore.SSROrbit, cssrClock: navstore.SSRClock, cssrCodeBias: navstore.SSRCodeBias,
		cssrPhaseBias: navstore.SSRPhaseBias, cssrURA: navstore.SSRURA}[sub]
	if sub == cssrCodeBias && d.has("-DIS_MCSSR_CB") {
		apply = false
	}
	for i := range m.sats {
		s := &m.sats[i]
		var ssr navstore.SSR
		ok := true
		switch sub {
		case cssrOrbit:
			n := 8
			if s.galileo {
				n = 10
			}
			ssr.IODE = b.Int(n)
			dr, da, dc := b.S(15), b.S(13), b.S(13)
			ok = dr != none15 && da != none13 && dc != none13
			ssr.Orbit = [3]float64{float64(dr) * 0.0016, float64(da) * 0.0064, float64(dc) * 0.0064}
		case cssrClock:
			c := b.S(15)
			ok = c != none15
			ssr.Clock[0] = float64(c) * 0.0016
		case cssrCodeBias, cssrPhaseBias:
			for k, code := range s.signals {
				if s.cellMask>>(len(s.signals)-1-k)&1 == 0 {
					continue
				}
				bias := &ssr.Bias[code]
				if sub == cssrCodeBias {
					if v := b.S(11); v != none11 {
						bias.HasCode, bias.Code = true, float32(float64(v)*0.02)
					}
				} else {
					v, di := b.S(15), b.Int(2)
					if v != none15 {
						// MALIB と同じく、単精度に丸めてから持つ。
						bias.HasPhase, bias.Phase, bias.Discontinuity = true, float64(float32(float64(v)*0.001)), di
					}
				}
			}
		case cssrURA:
			ssr.URA = b.Int(6)
		}
		if s.sat == 0 || !ok || !apply {
			continue
		}
		t := d.ssr.Edit(s.sat)
		t.Vendor = navstore.VendorL6
		t.Time[part], t.Interval[part], t.IOD[part] = m.time, interval, iod
		switch sub {
		case cssrOrbit:
			t.IODE, t.Orbit, t.OrbitRate = ssr.IODE, ssr.Orbit, ssr.OrbitRate
		case cssrClock:
			t.Clock = ssr.Clock
		case cssrCodeBias:
			for c := 1; c < len(t.Bias); c++ {
				t.Bias[c].HasCode, t.Bias[c].Code = ssr.Bias[c].HasCode, ssr.Bias[c].Code
			}
		case cssrPhaseBias:
			for c := 1; c < len(t.Bias); c++ {
				u, v := &t.Bias[c], &ssr.Bias[c]
				u.HasPhase, u.Phase, u.Discontinuity = v.HasPhase, v.Phase, v.Discontinuity
			}
			t.YawAngle, t.YawRate = 0, 0
		case cssrURA:
			t.URA = ssr.URA
		}
		d.ssr.Mark(s.sat)
	}
	return true
}
