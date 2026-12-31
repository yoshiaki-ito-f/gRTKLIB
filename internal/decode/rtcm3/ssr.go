package rtcm3

import (
	"iter"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// SSR のメッセージの種類。
const (
	ssrOrbit     = 1
	ssrClock     = 2
	ssrCodeBias  = 3
	ssrCombined  = 4 // 軌道と時計
	ssrURA       = 5
	ssrHighRate  = 6
	ssrPhaseBias = 7
)

// ssrLayout は、系ごとの衛星番号と IODE の書き方。
type ssrLayout struct {
	prnBits, prnBase int
	iode, crc        int // ビット数
	signals          []string
}

var (
	signalsGPS = []string{"1C", "1P", "1W", "1Y", "1M", "2C", "2D", "2S", "2L", "2X", "2P", "2W", "2Y", "2M", "5I", "5Q", "5X"}
	signalsGLO = []string{"1C", "1P", "2C", "2P", "4A", "4B", "6A", "6B", "3I", "3Q"}
	signalsGAL = []string{"1A", "1B", "1C", "1X", "1Z", "5I", "5Q", "5X", "7I", "7Q", "7X", "8I", "8Q", "8X", "6A", "6B", "6C", "6X", "6Z"}
	signalsQZS = []string{"1C", "1S", "1L", "2S", "2L", "2X", "5I", "5Q", "5X", "6S", "6L", "6X", "1X"}
	signalsBDS = []string{"2I", "2Q", "2X", "7I", "7Q", "7X", "6I", "6Q", "6X", "1D", "1P", "1X", "5D", "5P", "5X"}
	signalsSBS = []string{"1C", "5I", "5Q"}
)

var ssrLayouts = map[gnss.System]ssrLayout{
	gnss.GPS:     {6, 0, 8, 0, signalsGPS},
	gnss.GLONASS: {5, 0, 8, 0, signalsGLO},
	gnss.Galileo: {6, 0, 10, 0, signalsGAL},
	gnss.QZSS:    {4, 192, 8, 0, signalsQZS},
	gnss.BeiDou:  {6, 1, 10, 24, signalsBDS},
	gnss.SBAS:    {6, 120, 9, 24, signalsSBS},
}

// biasSignals は、バイアスを使うときにまとめて扱う信号。左の信号の値を、右の信号の値として
// 保管する。表に無い信号のバイアスは使わない。
var biasSignals = map[gnss.System]map[string]string{
	gnss.GPS: {"1C": "1C", "1P": "1W", "1W": "1W", "1S": "1X", "1L": "1X", "1X": "1X", "2S": "2X", "2L": "2X",
		"2X": "2X", "2P": "2W", "2W": "2W", "5I": "5X", "5Q": "5X", "5X": "5X"},
	gnss.GLONASS: {"1C": "1C", "1P": "1P", "2C": "2C", "2P": "2P"},
	gnss.Galileo: {"1C": "1X", "1B": "1X", "1X": "1X", "5I": "5X", "5Q": "5X", "5X": "5X"},
	gnss.QZSS: {"1C": "1C", "1S": "1X", "1L": "1X", "1X": "1X", "2S": "2X", "2L": "2X", "2X": "2X",
		"5I": "5X", "5Q": "5X", "5X": "5X"},
	gnss.BeiDou: {"2I": "2X", "2Q": "2X", "2X": "2X", "6I": "6X", "6Q": "6X", "6X": "6X", "7I": "7X", "7Q": "7X",
		"7X": "7X", "1D": "1X", "1P": "1X", "1X": "1X", "5D": "5X", "5P": "5X", "5X": "5X"},
}

// BiasSignal は、RTCM SSR のバイアスを保管するときの信号を返す。使わない信号なら 0。
func BiasSignal(sys gnss.System, c gnss.Code) gnss.Code {
	return gnss.ParseCode(biasSignals[sys][c.String()])
}

// igsSSR は、IGS SSR(4076)を読む。種類は、系ごとに 21、41、… から始まる7つ。
func (d *Decoder) igsSSR(r *bits.Reader) decode.Event {
	if r.Left() <= 3+8 {
		return decode.Invalid
	}
	r.Skip(3) // 版
	sub := r.Int(8)
	i, n := (sub-21)/20, (sub-21)%20
	if sub < 21 || i >= len(ssrSystems) || n > 6 {
		return decode.None
	}
	kinds := [...]int{ssrOrbit, ssrClock, ssrCombined, ssrHighRate, ssrCodeBias, ssrPhaseBias, ssrURA}
	return d.ssr(r, ssrSystems[i], kinds[n], true)
}

// ssr は、RTCM SSR と IGS SSR の1つのメッセージを読む。
func (d *Decoder) ssr(r *bits.Reader, sys gnss.System, kind int, igs bool) decode.Event {
	l, ok := ssrLayouts[sys]
	if !ok {
		return decode.None
	}
	countBits := 6
	if sys == gnss.QZSS {
		countBits = 4
	}
	if igs {
		countBits, l.prnBits, l.iode, l.crc = 6, 6, 8, 0
		switch sys {
		case gnss.BeiDou:
			l.prnBase = 0
		case gnss.SBAS:
			l.prnBase = 119
		}
	}
	timeBits := 20
	if sys == gnss.GLONASS && !igs {
		timeBits = 17
	}
	flags := 0 // 基準座標系か、位相バイアスの整合性の印
	switch kind {
	case ssrOrbit, ssrCombined:
		flags = 1
	case ssrPhaseBias:
		flags = 2
	}
	if r.Left() < timeBits+29+flags+countBits {
		return decode.Invalid
	}
	if timeBits == 17 {
		d.setGLOTime(r.Unsigned(17))
	} else {
		d.setTOW(r.Unsigned(20))
	}
	interval := decode.UpdateIntervals[r.U(4)]
	sync := r.Bool()
	regional := false
	if flags == 1 && !igs {
		regional = r.Bool()
	}
	iod := r.Int(4)
	r.Skip(16 + 4) // 提供者と解の番号
	if flags == 1 && igs {
		regional = r.Bool()
	}
	if flags == 2 {
		r.Skip(2)
	}
	n := r.Int(countBits)

	record := l.prnBits + map[int]int{ssrOrbit: 121 + l.iode + l.crc, ssrClock: 70, ssrCodeBias: 5,
		ssrCombined: 191 + l.iode + l.crc, ssrURA: 6, ssrHighRate: 22, ssrPhaseBias: 22}[kind]
	for ; n > 0 && r.Left() >= record; n-- {
		sat := gnss.NewSat(sys, r.Int(l.prnBits)+l.prnBase)
		s := new(navstore.SSR) // 範囲外の衛星の値を読み捨てる先
		if sat != 0 {
			s = d.SSR().Edit(sat)
			s.Vendor = navstore.VendorRTCM
		}
		set := func(part int) { s.Time[part], s.Interval[part], s.IOD[part] = d.time, interval, iod }
		if kind == ssrOrbit || kind == ssrCombined {
			s.IODE, s.IODCRC = r.Int(l.iode), r.Int(l.crc)
			if kind == ssrOrbit && sys == gnss.BeiDou { // Toe を8秒で割った値
				s.IODE *= 8
			}
			s.Orbit = [3]float64{r.Signed(22) * 1e-4, r.Signed(20) * 4e-4, r.Signed(20) * 4e-4}
			r.Skip(21 + 19 + 19) // 速度は、MALIB と同じく使わない
			s.OrbitRate = [3]float64{}
			s.RegionalDatum = regional
			set(navstore.SSROrbit)
		}
		switch kind {
		case ssrClock, ssrCombined:
			s.Clock = [3]float64{r.Signed(22) * 1e-4, r.Signed(21) * 1e-6, r.Signed(27) * 2e-8}
			set(navstore.SSRClock)
		case ssrURA:
			s.URA = r.Int(6)
			set(navstore.SSRURA)
		case ssrHighRate:
			s.HighRateClock = r.Signed(22) * 1e-4
			set(navstore.SSRHighRateClock)
		case ssrCodeBias:
			var bias biases
			for m := r.Int(5); m > 0 && r.Left() >= 19; m-- {
				b := bias.at(l.signals, r.Int(5))
				b.HasCode, b.Code = true, float32(r.Signed(14)*0.01)
			}
			for c, b := range bias.selected(sys) {
				s.Bias[c].HasCode, s.Bias[c].Code = true, b.Code
			}
			set(navstore.SSRCodeBias)
		case ssrPhaseBias:
			var bias biases
			m := r.Int(5)
			yaw, yawRate := r.Unsigned(9)/256*180, r.Signed(8)/8192*180
			size := 49
			if igs {
				size = 32
			}
			for ; m > 0 && r.Left() >= size; m-- {
				b := bias.at(l.signals, r.Int(5))
				r.Skip(1 + 2) // 整数性の印
				b.HasPhase, b.Discontinuity = true, r.Int(4)
				b.Phase = r.Signed(20) * 0.0001
				if !igs {
					b.PhaseStd = float32(r.Unsigned(17) * 0.0001)
				}
			}
			if biasSignals[sys] == nil {
				continue
			}
			s.YawAngle, s.YawRate = yaw, yawRate
			for c, b := range bias.selected(sys) {
				u := &s.Bias[c]
				u.HasPhase, u.Phase, u.PhaseStd, u.Discontinuity = true, b.Phase, b.PhaseStd, b.Discontinuity
			}
			set(navstore.SSRPhaseBias)
			continue // MALIB と同じく、位相バイアスだけでは更新とみなさない
		}
		if sat != 0 {
			d.SSR().Mark(sat)
		}
	}
	if sync {
		return decode.None
	}
	return decode.Correction
}

// biases は、1つの衛星の届いたバイアス。添字は届いた信号の観測コードで、0 は未定義の信号。
type biases [gnss.MaxCode + 1]navstore.SignalBias

func (b *biases) at(signals []string, id int) *navstore.SignalBias {
	if id >= len(signals) {
		return &b[0]
	}
	return &b[gnss.ParseCode(signals[id])]
}

// selected は、使う信号と、そのバイアスを順に返す。同じ信号にまとまるものが
// 複数あれば、観測コードの番号が大きい方が後に来る。
func (b *biases) selected(sys gnss.System) iter.Seq2[gnss.Code, *navstore.SignalBias] {
	return func(yield func(gnss.Code, *navstore.SignalBias) bool) {
		for c := 1; c < len(b); c++ {
			if !b[c].HasCode && !b[c].HasPhase {
				continue
			}
			if to := BiasSignal(sys, gnss.Code(c)); to != 0 && !yield(to, &b[c]) {
				return
			}
		}
	}
}
