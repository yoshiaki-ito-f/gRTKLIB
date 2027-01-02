// Package rtcm3 は RTCM 3 の観測、放送暦、観測点の情報、SSR を解読する。
package rtcm3

import (
	"math"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/qzsl6"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const (
	preamble = 0xD3
	headLen  = 3 // 同期符号と長さ
	crcLen   = 3
	maxLen   = headLen + 1023 + crcLen
	day      = 86400.0
	halfWeek = 302400.0
)

// Decoder は、1つの入力の解読状態。
type Decoder struct {
	opt   decode.Options
	staID int // -STA で指定した局。-1 なら指定なし
	time  gtime.Time
	buf   [maxLen]byte
	n     int
	need  int // 見出しで分かる、1つのメッセージの長さ

	obs     []gnss.Observation
	obsTime gtime.Time
	obsDone bool // obs が1エポック分そろい、次の観測で空にする
	arc     [gnss.MaxSat + 1][gnss.NumSignals]arc
	channel [27]int   // GLONASS の周波数チャンネル+8。0 は不明
	counts  [4096]int // 受けたメッセージの番号ごとの数

	station   gnss.Station
	stationID int

	eph     [2][gnss.MaxSat + 1]*navstore.Ephemeris // 後ろは Galileo の F/NAV
	glo     [28]*navstore.GLOEphemeris              // 添字はスロット番号
	lastEph *navstore.Ephemeris
	lastGLO *navstore.GLOEphemeris

	l6 *qzsl6.Decoder // 4050 で届く L6。SSR の表も兼ねる
}

// arc は、1つの信号の位相の連続性。
type arc struct {
	lock  int
	phase float64 // 1002〜1012 の位相と擬似距離の差(cycle)
}

// New は解読器を作る。
func New(opt decode.Options) *Decoder {
	d := &Decoder{opt: opt, time: opt.Time, staID: -1, l6: qzsl6.New(opt)}
	if _, s, ok := strings.Cut(opt.Codes, "-STA="); ok {
		s, _, _ = strings.Cut(s, " ")
		if n, err := strconv.Atoi(s); err == nil {
			d.staID = n
		}
	}
	return d
}

// Time は、最後に解読したメッセージの時刻(GPS時刻)を返す。
func (d *Decoder) Time() gtime.Time { return d.time }

// Observations は、そろった1エポックの観測を返す。次の Byte を呼ぶまで有効。
func (d *Decoder) Observations() []gnss.Observation { return d.obs }

// Ephemeris は、最後に解読した放送暦を返す。どちらか一方だけが nil でない。
func (d *Decoder) Ephemeris() (*navstore.Ephemeris, *navstore.GLOEphemeris) {
	return d.lastEph, d.lastGLO
}

// Station は観測点の情報を返す。
func (d *Decoder) Station() *gnss.Station { return &d.station }

// StationID は、受けている局の番号を返す。まだ無ければ 0。
func (d *Decoder) StationID() int { return d.stationID }

// SSR は、解読中の SSR の表を返す。
func (d *Decoder) SSR() *navstore.SSRTable { return d.l6.SSR() }

// TakeRegion は、4050 の L6D で新しく届いた電離層補正を返す。無ければ nil。
func (d *Decoder) TakeRegion() *navstore.Region { return d.l6.TakeRegion() }

// GLOChannels は、観測のメッセージで分かった GLONASS の周波数チャンネル+8 を返す。
func (d *Decoder) GLOChannels() [27]int { return d.channel }

// Messages は、受けたメッセージの番号ごとの数を返す。
func (d *Decoder) Messages() map[int]int {
	m := map[int]int{}
	for k, n := range d.counts {
		if n > 0 {
			m[k] = n
		}
	}
	return m
}

// Byte は1バイトを加える。
func (d *Decoder) Byte(b byte) decode.Event {
	if d.n == 0 && b != preamble {
		return decode.None
	}
	d.buf[d.n] = b
	d.n++
	if d.n == headLen {
		r := bits.Reader{Buf: d.buf[:headLen], Pos: 14}
		d.need = headLen + r.Int(10) + crcLen
	}
	if d.n < headLen || d.n < d.need {
		return decode.None
	}
	msg := d.buf[:d.n-crcLen]
	r := bits.Reader{Buf: d.buf[:d.n], Pos: len(msg) * 8}
	d.n = 0
	if uint64(bits.CRC24Q(msg)) != r.U(24) {
		return decode.None
	}
	return d.message(msg)
}

func (d *Decoder) has(opt string) bool { return strings.Contains(d.opt.Codes, opt) }

// ssrSystems は、RTCM SSR と IGS SSR の系の並び。IGS SSR の種類は 21 から20ごとに並ぶ。
var ssrSystems = [...]gnss.System{gnss.GPS, gnss.GLONASS, gnss.Galileo, gnss.QZSS, gnss.BeiDou, gnss.SBAS}

// message は、同期符号から始まり検査符号を除いた1つのメッセージを解読する。
func (d *Decoder) message(msg []byte) decode.Event {
	if d.has("-RT_INP") { // 実時間の入力では計算機の時刻を基準にする
		now := d.opt.Now()
		d.time = gtime.Time{Sec: now.Sec}
	}
	r := bits.Reader{Buf: msg, Pos: headLen * 8}
	kind := r.Int(12)
	d.counts[kind]++
	if kind >= 1071 && kind <= 1137 {
		systems := [...]gnss.System{gnss.GPS, gnss.GLONASS, gnss.Galileo, gnss.SBAS, gnss.QZSS, gnss.BeiDou, gnss.NavIC}
		if n := (kind - 1070) % 10; n >= 1 && n <= 7 {
			return d.msm(&r, systems[(kind-1070)/10], n)
		}
		return decode.None
	}
	switch kind {
	case 1001, 1002, 1003, 1004:
		return d.legacyObs(&r, kind-1000, false)
	case 1009, 1010, 1011, 1012:
		return d.legacyObs(&r, kind-1008, true)
	case 1005, 1006:
		return d.position(&r, kind == 1006)
	case 1007, 1008, 1033:
		return d.antenna(&r, kind)
	case 1230:
		return d.gloBias(&r)
	case 1019:
		return d.gps(&r)
	case 1020:
		return d.glonass(&r)
	case 1041:
		return d.navic(&r)
	case 1042, 63: // 63 は草案の番号
		return d.beidou(&r)
	case 1044:
		return d.qzss(&r)
	case 1045:
		return d.galileo(&r, true)
	case 1046:
		return d.galileo(&r, false)
	case 1057, 1058, 1059, 1060, 1061, 1062:
		return d.ssr(&r, gnss.GPS, kind-1056, false)
	case 1063, 1064, 1065, 1066, 1067, 1068:
		return d.ssr(&r, gnss.GLONASS, kind-1062, false)
	case 1265, 11:
		return d.ssr(&r, gnss.GPS, ssrPhaseBias, false)
	case 1266:
		return d.ssr(&r, gnss.GLONASS, ssrPhaseBias, false)
	case 1267, 12:
		return d.ssr(&r, gnss.Galileo, ssrPhaseBias, false)
	case 1268, 13:
		return d.ssr(&r, gnss.QZSS, ssrPhaseBias, false)
	case 14:
		return d.ssr(&r, gnss.BeiDou, ssrPhaseBias, false)
	case 4076:
		return d.igsSSR(&r)
	case 4050:
		return d.rawL6(msg)
	}
	if kind >= 1240 && kind <= 1263 { // 草案
		systems := [...]gnss.System{gnss.Galileo, gnss.QZSS, gnss.SBAS, gnss.BeiDou}
		return d.ssr(&r, systems[(kind-1240)/6], (kind-1240)%6+1, false)
	}
	return decode.None
}

// rawL6 は、4050(QZSS L6 の生データ)を解読する。
func (d *Decoder) rawL6(msg []byte) decode.Event {
	if len(msg) != 222 {
		return decode.Invalid
	}
	l6 := append([]byte{0x1A, 0xCF, 0xFC, 0x1D}, msg[8:]...)
	ev := d.l6.Message(l6[:qzsl6.MessageLen])
	if ev == decode.Correction {
		d.time = d.l6.Time()
	}
	return ev
}

// setTOW は、週内の秒から時刻を決める。週は直前の時刻に近い方にする。
func (d *Decoder) setTOW(tow float64) {
	d.ensureTime()
	d.time = decode.AdjustWeek(d.time, tow)
}

func (d *Decoder) ensureTime() {
	if d.time.IsZero() {
		d.time = d.opt.Now()
	}
}

// setGLOTime は、GLONASS の時刻(UTC+3時間)の日内の秒から時刻を決める。
func (d *Decoder) setGLOTime(tod float64) {
	d.ensureTime()
	w, tow := gtime.GPSToUTC(d.time).Add(10800).GPS()
	now := math.Mod(tow, day)
	switch {
	case tod < now-day/2:
		tod += day
	case tod > now+day/2:
		tod -= day
	}
	d.time = gtime.UTCToGPS(gtime.FromGPS(w, tow-now+tod).Add(-10800))
}

// checkStation は、局の番号が使う局と同じかどうかを返す。番号が変わったら、
// そのメッセージだけを捨て、次から新しい番号に切り替える。
func (d *Decoder) checkStation(id int) bool {
	if d.staID >= 0 && id != d.staID {
		return false
	}
	if d.stationID == 0 || d.obsDone {
		d.stationID = id
	} else if id != d.stationID {
		d.stationID = 0
		return false
	}
	return true
}
