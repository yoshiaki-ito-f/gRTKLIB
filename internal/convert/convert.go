// Package convert は、受信したデータを解読し、指定された RTCM3 のメッセージに変換する。
//
// 時計は使わない。定期に送るメッセージの時期は、渡された経過時間か、観測の時刻で決める。
package convert

import (
	"fmt"
	"math"
	"runtime/debug"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/binex"
	rtcmin "github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/encode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

const (
	maxMessages     = 31   // 1013 に書ける数
	stationInterval = 30.0 // 間隔の指定が無いときに、観測点の情報を送る間隔(s)
)

// Message は、送るメッセージと間隔。
type Message = rtcm3.Schedule

// DefaultMessages は、メッセージの指定が無いときに送るもの。
const DefaultMessages = "1004,1019"

// ParseMessages は、「番号」か「番号(間隔の秒)」をコンマで区切った並びを読む。
func ParseMessages(s string) ([]Message, error) {
	var list []Message
	for item := range strings.SplitSeq(s, ",") {
		item = strings.TrimSpace(item)
		if item == "" {
			continue
		}
		number, rest, has := strings.Cut(item, "(")
		var m Message
		var err error
		if m.Message, err = strconv.Atoi(strings.TrimSpace(number)); err == nil && has {
			v, ok := strings.CutSuffix(rest, ")")
			if m.Interval, err = strconv.ParseFloat(strings.TrimSpace(v), 64); !ok || !(m.Interval >= 0 && m.Interval <= 86400) {
				err = strconv.ErrSyntax
			}
		}
		if err != nil {
			return nil, fmt.Errorf("invalid message: %s", item)
		}
		if rtcm3.KindOf(m.Message) == rtcm3.Unsupported {
			return nil, fmt.Errorf("unsupported message: %d", m.Message)
		}
		list = append(list, m)
	}
	if len(list) == 0 {
		return nil, fmt.Errorf("no message is given")
	}
	if len(list) > maxMessages {
		return nil, fmt.Errorf("too many messages: up to %d", maxMessages)
	}
	return list, nil
}

// Options は、変換の設定。
type Options struct {
	Format config.InputFormat // 入力の形式。RTCM3 か BINEX
	Codes  string             // 受信機オプション
	Time   gtime.Time         // 週番号を決める基準の時刻。ゼロ値なら計算機の時計を使う

	// StationID は、書く局の番号。0 なら、入力の番号を使う。0 でなければ、観測点の情報は Station を優先し、
	// 無い項目を入力で補う。0 なら入力を優先し、無い項目を Station で補う。
	StationID int
	Station   gnss.Station

	Virtual bool // 定期に送る時期を、観測の時刻で決める

	// Write は、番号 i の出力に1つのメッセージを送る。msg は、戻ると書き換わる。
	Write func(i int, msg []byte)
	// Warn は、変換の途中で気付いた問題を知らせる。
	Warn func(format string, a ...any)
}

// Supported は、変換の入力にできる形式かどうかを返す。
func Supported(f config.InputFormat) bool { return f == config.InputRTCM3 || f == config.InputBINEX }

// decoder は、変換の入力の解読器。
type decoder interface {
	Byte(b byte) decode.Event
	Time() gtime.Time
	Observations() []gnss.Observation
	Ephemeris() (*navstore.Ephemeris, *navstore.GLOEphemeris)
	Station() *gnss.Station
	GLOChannels() [27]int
}

// Converter は、1つの入力から、いくつかの出力のメッセージを作る。解読は1回だけ行う。
type Converter struct {
	opt  Options
	dec  decoder
	outs []*output

	eph [2][gnss.MaxSat + 1]*navstore.Ephemeris // 最新の暦。後ろは Galileo の F/NAV
	glo [gnss.MaxSat + 1]*navstore.GLOEphemeris

	began gtime.Time // 最初の観測の時刻。Virtual で使う
	buf   []byte
}

// output は、1つの出力の状態。
type output struct {
	enc    *rtcm3.Encoder
	list   []Message
	last   []float64  // list ごとの、前に送った時期
	sat    []gnss.Sat // list ごとの、前に暦を送った衛星
	warned []bool
}

// New は、list の要素ごとに1つの出力を持つ Converter を作る。要素が空の出力には、何も送らない。
func New(o Options, list [][]Message) *Converter {
	if o.Warn == nil {
		o.Warn = func(string, ...any) {}
	}
	c := &Converter{opt: o}
	c.reset()
	for _, l := range list {
		c.outs = append(c.outs, &output{enc: rtcm3.New(o.StationID), list: l, last: make([]float64, len(l)), sat: make([]gnss.Sat, len(l)), warned: make([]bool, len(l))})
	}
	return c
}

// reset は、解読器を作り直す。
func (c *Converter) reset() {
	// 同じ暦が繰り返し届いても、届くたびに送る。
	opt := decode.Options{Time: c.opt.Time, Codes: strings.TrimSpace("-EPHALL " + c.opt.Codes)}
	if c.opt.Format == config.InputBINEX {
		c.dec = binex.New(opt)
	} else {
		c.dec = rtcmin.New(opt)
	}
}

// Feed は、届いたデータ b を変換する。tick は、始めてからの時間(s)で、Virtual では使わない。
func (c *Converter) Feed(b []byte, tick float64) {
	for len(b) > 0 {
		b = b[c.feed(b):]
	}
	c.Cycle(tick)
}

// feed は、b を変換して、読んだ長さを返す。回復できない誤りが起きたら、解読器を作り直す。
func (c *Converter) feed(b []byte) (n int) {
	defer func() {
		if e := recover(); e != nil {
			c.opt.Warn("internal error while converting; decoder was reset: %v\n%s", e, debug.Stack())
			if t := c.dec.Time(); !t.IsZero() {
				c.opt.Time = t
			}
			c.reset()
		}
	}()
	for _, v := range b {
		n++
		switch c.dec.Byte(v) {
		case decode.Observation:
			c.observation(c.dec.Observations())
		case decode.Ephemeris:
			c.ephemeris(c.dec.Ephemeris())
		}
	}
	return n
}

// send は、buf にたまったメッセージを、1つずつ番号 i の出力へ送る。
func (c *Converter) send(i int) {
	for b := c.buf; len(b) > 0; {
		n := int(b[1]&3)<<8 | int(b[2]) + 6
		c.opt.Write(i, b[:n])
		b = b[n:]
	}
	c.buf = c.buf[:0]
}

// stationID は、メッセージに書く局の番号を返す。
func (c *Converter) stationID() int {
	if d, ok := c.dec.(*rtcmin.Decoder); ok && c.opt.StationID == 0 {
		return d.StationID()
	}
	return c.opt.StationID
}

// due は、時刻 t が間隔 interval の倍数かどうかを返す。
func due(t gtime.Time, interval float64) bool {
	_, tow := t.GPS()
	return interval <= 0 || math.Mod(tow+gtime.Tolerance, interval) <= 2*gtime.Tolerance
}

// observation は、1エポックの観測を送る。
func (c *Converter) observation(obs []gnss.Observation) {
	if len(obs) == 0 {
		return
	}
	t := obs[len(obs)-1].Time
	channels := c.dec.GLOChannels()
	for i, o := range c.outs {
		if len(o.list) == 0 {
			continue
		}
		o.enc.StationID = c.stationID()
		for prn, v := range channels {
			s := gnss.NewSat(gnss.GLONASS, prn+1)
			if s == 0 {
				continue
			}
			if g := c.glo[s]; g != nil { // 暦の値を優先する
				o.enc.SetGLOChannel(s, g.FCN)
			} else if v != 0 {
				o.enc.SetGLOChannel(s, v-8)
			}
		}
		o.enc.Observe(obs)
		last := -1
		send := func(m Message) bool { return rtcm3.KindOf(m.Message) == rtcm3.Observation && due(t, m.Interval) }
		for k, m := range o.list {
			if send(m) {
				last = k
			}
		}
		for k, m := range o.list {
			if send(m) {
				c.buf = o.enc.AppendObservations(c.buf, m.Message, t, obs, k != last)
			}
		}
		c.send(i)
	}
	if c.opt.Virtual {
		if c.began.IsZero() {
			c.began = t
		}
		c.cycle(t.Sub(c.began))
	}
}

// ephemeris は、届いた暦を覚え、間隔の指定が無いメッセージで送る。
func (c *Converter) ephemeris(eph *navstore.Ephemeris, glo *navstore.GLOEphemeris) {
	switch {
	case eph != nil:
		v := *eph
		set := 0
		if v.Sat.System() == gnss.Galileo {
			set = v.Type
		}
		if v.Fit == 0 && (c.opt.Format == config.InputRTCM3 || v.Sat.System() == gnss.QZSS) { // 有効期間が標準より長いことを、解読器は 0 で表す
			v.Fit = 6
		}
		c.eph[set][v.Sat], eph = &v, &v
	case glo != nil:
		v := *glo
		c.glo[v.Sat] = &v
	default:
		return
	}
	for i, o := range c.outs {
		for _, m := range o.list {
			if rtcm3.KindOf(m.Message) != rtcm3.Ephemeris || m.Interval > 0 {
				continue
			}
			if glo != nil {
				if m.Message == 1020 {
					c.buf = o.enc.AppendGLOEphemeris(c.buf, glo)
				}
			} else {
				c.buf = o.enc.AppendEphemeris(c.buf, m.Message, eph)
			}
		}
		c.send(i)
	}
}

// Cycle は、間隔を決めて送る暦と、観測点の情報のうち、時期の来たものを送る。Virtual では何もしない。
func (c *Converter) Cycle(tick float64) {
	if !c.opt.Virtual {
		c.cycle(tick)
	}
}

func (c *Converter) cycle(tick float64) {
	for _, kind := range [...]rtcm3.Kind{rtcm3.Ephemeris, rtcm3.Station} {
		for i, o := range c.outs {
			for k, m := range o.list {
				interval := m.Interval
				if rtcm3.KindOf(m.Message) != kind || kind == rtcm3.Ephemeris && interval <= 0 {
					continue
				}
				if interval <= 0 {
					interval = stationInterval
				}
				if o.last[k] > tick { // 観測の時刻が戻った
					o.last[k] = tick
				}
				if tick-o.last[k] < interval-1e-6 {
					continue
				}
				o.last[k] = tick
				if kind == rtcm3.Ephemeris {
					c.nextEphemeris(o, k)
				} else {
					c.station(i, o, k)
				}
			}
			c.send(i)
		}
	}
}

// nextEphemeris は、前に送った衛星の次の、暦のある衛星の暦を送る。
func (c *Converter) nextEphemeris(o *output, k int) {
	msg := o.list[k].Message
	for i := range gnss.MaxSat {
		s := gnss.Sat((int(o.sat[k])+i)%gnss.MaxSat + 1)
		if msg == 1020 {
			if g := c.glo[s]; g != nil {
				o.sat[k], c.buf = s, o.enc.AppendGLOEphemeris(c.buf, g)
				return
			}
			continue
		}
		for _, set := range c.eph {
			if e := set[s]; e != nil && rtcm3.EphemerisMessage(msg, e) {
				o.sat[k], c.buf = s, o.enc.AppendEphemeris(c.buf, msg, e)
				return
			}
		}
	}
}

// station は、観測点の情報を送る。中身が分からないメッセージは送らず、1度だけ知らせる。RTKLIB は、0 や
// 空のまま送る。
func (c *Converter) station(i int, o *output, k int) {
	s := merge(c.dec.Station(), &c.opt.Station)
	if c.opt.StationID != 0 {
		s = merge(&c.opt.Station, c.dec.Station())
	}
	msg, missing := o.list[k].Message, ""
	switch msg {
	case 1013:
		if c.dec.Time().IsZero() {
			return
		}
	case 1005, 1006:
		if s.Pos == (coord.ECEF{}) {
			missing = "position"
		}
	case 1007, 1008:
		if s.Antenna == "" {
			missing = "antenna type"
		}
	case 1033:
		if s.Antenna == "" && s.Receiver == "" {
			missing = "antenna type and receiver type"
		}
	case 1230:
		if s.GLOBias == ([4]float64{}) && !s.GLOAligned {
			missing = "GLONASS code-phase bias"
		}
	}
	if missing != "" {
		if !o.warned[k] {
			o.warned[k] = true
			c.opt.Warn("output%d: message %d is not sent until its content is known: %s", i+1, msg, missing)
		}
		return
	}
	o.enc.StationID = c.stationID()
	if msg == 1013 {
		c.buf = o.enc.AppendSchedule(c.buf, c.dec.Time(), o.list)
	} else {
		c.buf = o.enc.AppendStation(c.buf, msg, &s)
	}
}

// merge は、a に無い項目を b で補う。一緒に使う項目は、まとめて補う。
func merge(a, b *gnss.Station) gnss.Station {
	s := *a
	if s.Pos == (coord.ECEF{}) {
		s.Pos, s.Height = b.Pos, b.Height
	}
	if s.Antenna == "" {
		s.Antenna, s.AntennaSerial, s.AntennaSetup = b.Antenna, b.AntennaSerial, b.AntennaSetup
	}
	if s.Receiver == "" {
		s.Receiver, s.ReceiverVersion, s.ReceiverSerial = b.Receiver, b.ReceiverVersion, b.ReceiverSerial
	}
	if s.GLOBias == ([4]float64{}) && !s.GLOAligned {
		s.GLOBias, s.GLOAligned = b.GLOBias, b.GLOAligned
	}
	return s
}
