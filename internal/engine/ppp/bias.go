package ppp

import (
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// source は、バイアスの供給元。0 は値が無いことを表す。
type source uint8

const (
	sourceL6 source = iota + 1
	sourceRTCM
	sourceSINEX
	sourceDCB
	sourceFCB
)

// signalBias は、観測に足すバイアス(m)。
type signalBias struct {
	code, phase             float64
	codeSource, phaseSource source
}

// policy は、バイアスの無い信号の扱い。
type policy int

const (
	usePlain       policy = 0  // そのまま使う
	needCode       policy = 1  // 衛星と受信機の符号バイアスが無ければ使わない
	needBoth       policy = 2  // 衛星の符号か位相のバイアスが無ければ使わない
	needBothBySSR6 policy = 10 // needBoth と同じ。L6E のバイアスを使っている間だけ、自動で選ぶ
)

const maxAgeL6Bias = 60 // L6E のバイアスを使ってよい時間(s)

// biases は、いま使うバイアスを選んで持つ。代替の補正を使わない設定では、供給が途切れても
// 最後の値を使い続ける。
type biases struct {
	cfg     *config.Config
	station string
	policy  policy

	maxAgePhase6, maxAgeCode3, maxAgePhase3 int

	sat      [gnss.MaxSat + 1][gnss.MaxCode + 1]signalBias
	rcvSat   map[gnss.Sat]map[gnss.Code]float64 // 受信機の、衛星ごとの符号バイアス
	rcvSys   map[gnss.System]map[gnss.Code]float64
	ssrCodes [3]map[gnss.System]*[gnss.MaxCode + 1]gnss.Code // 添字は navstore.Vendor
}

func newBiases(cfg *config.Config, station string) *biases {
	age := func(name string) int { return int(option(cfg.RTCMOpt, name, maxAgeL6Bias)) }
	b := &biases{cfg: cfg, station: station, policy: policy(cfg.Bias.Uncorrected),
		maxAgePhase6: age("-SSR_MAXAGE="), maxAgeCode3: age("-RTCM_CB_VALID="), maxAgePhase3: age("-RTCM_PB_VALID=")}
	b.ssrCodes[navstore.VendorL6] = codeTable(l6Codes)
	b.ssrCodes[navstore.VendorRTCM] = codeTable(rtcmCodes)
	return b
}

// option は、「-名前=値」の形の指定から値を読む。無ければ def を返す。
func option(text, name string, def float64) float64 {
	_, rest, ok := strings.Cut(text, name)
	if !ok {
		return def
	}
	f := strings.Fields(rest)
	if len(f) == 0 {
		return def
	}
	if v, err := strconv.ParseFloat(f[0], 64); err == nil {
		return v
	}
	return def
}

// 観測の信号から、SSR のバイアスを引く信号への対応。「引く信号:観測の信号」を並べる。
var (
	l6Codes = map[gnss.System]string{
		gnss.GPS:     "1C:1C 1W:1P,1W 1X:1S,1L,1X 2X:2S,2L,2X 2W:2P,2W 5I:5I 5Q:5Q 5X:5X",
		gnss.GLONASS: "1C:1C,1P 2C:2C,2P",
		gnss.Galileo: "1X:1C,1B,1X 5X:5I,5Q,5X 7X:7I,7Q,7X 6B:6B,6C,6X",
		gnss.QZSS:    "1C:1C 1X:1S,1L,1X 2X:2S,2L,2X 5X:5I,5Q,5X 1E:1E",
		gnss.BeiDou:  "2I:2I,2Q,2X 6I:6I,6Q,6X 7I:7I,7Q,7X 5D:5D 5P:5P 5X:5X 1D:1D 1P:1P 1X:1X 7D:7D",
	}
	rtcmCodes = map[gnss.System]string{
		gnss.GPS:     "1C:1C 1W:1P,1W 1X:1S,1L,1X 2X:2S,2L,2X 2W:2P,2W 5X:5I,5Q,5X",
		gnss.GLONASS: "1C:1C 1P:1P 2C:2C 2P:2P",
		gnss.Galileo: "1X:1C,1B,1X 5X:5I,5Q,5X",
		gnss.QZSS:    "1C:1C 1X:1S,1L,1X 2X:2S,2L,2X 5X:5I,5Q,5X",
		gnss.BeiDou:  "2X:2I,2Q,2X 6X:6I,6Q,6X 7X:7I,7Q,7X 1X:1D,1P,1X 5X:5D,5P,5X",
	}
	code1C, code2C = gnss.ParseCode("1C"), gnss.ParseCode("2C")
	code5Q, code5X = gnss.ParseCode("5Q"), gnss.ParseCode("5X")
)

func codeTable(text map[gnss.System]string) map[gnss.System]*[gnss.MaxCode + 1]gnss.Code {
	out := map[gnss.System]*[gnss.MaxCode + 1]gnss.Code{}
	for sys, s := range text {
		t := new([gnss.MaxCode + 1]gnss.Code)
		for _, f := range strings.Fields(s) {
			to, from, _ := strings.Cut(f, ":")
			for _, c := range strings.Split(from, ",") {
				t[gnss.ParseCode(c)] = gnss.ParseCode(to)
			}
		}
		out[sys] = t
	}
	return out
}

// ssrCode は、観測の信号 c のバイアスを SSR から引くときの信号を返す。無ければ 0。
func (b *biases) ssrCode(v navstore.Vendor, sys gnss.System, c gnss.Code) gnss.Code {
	if int(v) >= len(b.ssrCodes) || b.ssrCodes[v] == nil {
		return c
	}
	if t := b.ssrCodes[v][sys]; t != nil {
		return t[c]
	}
	return 0
}

// update は、時刻 t に使うバイアスを選ぶ。
func (b *biases) update(t gtime.Time, nav navstore.View, role navstore.Role, eph config.EphMode) {
	if b.cfg.Subopt != config.SubOff {
		clear(b.sat[:])
	}
	vendor := navstore.VendorL6
	for s := gnss.Sat(1); s <= gnss.MaxSat; s++ {
		if c := nav.SSR(role, s); c != nil && c.Vendor != navstore.NoVendor {
			vendor = c.Vendor
			break
		}
	}
	if eph != config.EphSSRAPC && eph != config.EphSSRCOM {
		vendor = navstore.NoVendor
	}
	file := nav.Biases()
	if file == nil {
		file = new(navstore.Biases)
	}
	b.updateCode(t, nav, role, vendor, file)
	b.updatePhase(t, nav, role, vendor, file)
	b.updateReceiver(t, file)
}

// strict は、L6E のバイアスを使っているかどうかで、バイアスの無い信号の扱いを変える。
func (b *biases) strict(on bool) {
	if on && b.policy == usePlain {
		b.policy = needBothBySSR6
	} else if !on && b.policy == needBothBySSR6 {
		b.policy = usePlain
	}
}

func (b *biases) updateCode(t gtime.Time, nav navstore.View, role navstore.Role, vendor navstore.Vendor, file *navstore.Biases) {
	want := b.cfg.Bias.Code
	may := func(s config.BiasSource) bool { return want == config.BiasAuto || want == s }
	n := 0
	if may(config.BiasL6E) && vendor == navstore.VendorL6 {
		n = b.fromSSR(t, nav, role, navstore.SSRCodeBias, maxAgeL6Bias, sourceL6)
	}
	if b.strict(n > 0 || want == config.BiasL6E); n > 0 || want == config.BiasL6E {
		return
	}
	if may(config.BiasSINEX) && b.cfg.Bias.MaxAge >= 0 {
		n = b.fromRecords(t, &file.Code, func(o *signalBias, v float64) { o.code, o.codeSource = v, sourceSINEX }, nil, &file.Phase)
	}
	if n > 0 || want == config.BiasSINEX {
		return
	}
	if may(config.BiasFile) {
		for s := range file.DCB {
			if v := file.DCB[s].P1C1; v != 0 {
				o := &b.sat[s][code1C]
				o.code, o.codeSource = v, sourceDCB
				n++
			}
			if v := file.DCB[s].P2C2; v != 0 {
				o := &b.sat[s][code2C]
				o.code, o.codeSource = v, sourceDCB
				n++
			}
		}
	}
	if n > 0 || want == config.BiasFile {
		return
	}
	if may(config.BiasRTCM) && vendor == navstore.VendorRTCM {
		b.fromSSR(t, nav, role, navstore.SSRCodeBias, b.maxAgeCode3, sourceRTCM)
	}
}

func (b *biases) updatePhase(t gtime.Time, nav navstore.View, role navstore.Role, vendor navstore.Vendor, file *navstore.Biases) {
	want := b.cfg.Bias.Phase
	may := func(s config.BiasSource) bool { return want == config.BiasAuto || want == s }
	n := 0
	if may(config.BiasL6E) && vendor == navstore.VendorL6 {
		n = b.fromSSR(t, nav, role, navstore.SSRPhaseBias, b.maxAgePhase6, sourceL6)
	}
	if b.strict(n > 0 || want == config.BiasL6E); n > 0 || want == config.BiasL6E {
		return
	}
	if may(config.BiasSINEX) {
		n = b.fromRecords(t, &file.Phase, func(o *signalBias, v float64) { o.phase, o.phaseSource = v, sourceSINEX }, sameBias, &file.Code)
	}
	if n > 0 || want == config.BiasSINEX {
		return
	}
	if may(config.BiasFile) && b.cfg.Bias.MaxAge >= 0 {
		n = b.fromRecords(t, &file.FCB, func(o *signalBias, v float64) { o.phase, o.phaseSource = v, sourceFCB }, nil, nil)
	}
	if n > 0 || want == config.BiasFile {
		return
	}
	if may(config.BiasRTCM) && vendor == navstore.VendorRTCM {
		b.fromSSR(t, nav, role, navstore.SSRPhaseBias, b.maxAgePhase3, sourceRTCM)
	}
}

// fromSSR は、古さが maxAge 秒以内の SSR のバイアスを写し、写した数を返す。
func (b *biases) fromSSR(t gtime.Time, nav navstore.View, role navstore.Role, part, maxAge int, from source) (n int) {
	for s := gnss.Sat(1); s <= gnss.MaxSat; s++ {
		ssr := nav.SSR(role, s)
		if ssr == nil || t.Sub(ssr.Time[part]) > float64(maxAge) {
			continue
		}
		has := func(c gnss.Code) bool {
			if part == navstore.SSRCodeBias {
				return ssr.Bias[c].HasCode
			}
			return ssr.Bias[c].HasPhase
		}
		sys := s.System()
		for c := gnss.Code(1); c <= gnss.MaxCode; c++ {
			from1 := b.ssrCode(ssr.Vendor, sys, c)
			if from1 == 0 {
				continue
			}
			if sys == gnss.GPS && from1 == code5Q && !has(code5Q) {
				from1 = code5X
			}
			if !has(from1) {
				continue
			}
			o, v := &b.sat[s][c], &ssr.Bias[from1]
			if part == navstore.SSRCodeBias {
				o.code, o.codeSource = float64(v.Code), from
			} else if o.phase, o.phaseSource = v.Phase, from; from == sourceRTCM {
				o.phase = -v.Phase
			}
			n++
		}
	}
	return n
}

// sameBias は、位相バイアスが無いときに代わりに使う信号。「無い信号:代わりの信号」を並べる。
var sameBias = map[gnss.System][][2]gnss.Code{
	gnss.GPS:     {{gnss.ParseCode("1C"), gnss.ParseCode("1W")}},
	gnss.Galileo: {{gnss.ParseCode("1X"), gnss.ParseCode("1C")}, {code5X, code5Q}},
	gnss.QZSS:    {{gnss.ParseCode("1X"), gnss.ParseCode("1L")}, {code5X, code5Q}},
	gnss.BeiDou:  {{gnss.ParseCode("1X"), gnss.ParseCode("1P")}, {code5X, gnss.ParseCode("5P")}},
}

type records = [gnss.MaxSat + 1][]navstore.BiasRecord

// fromRecords は、時刻 t に有効な、ファイルのバイアスを写す。有効なものが(other を含めて)
// 1つも無く、有効期限を延ばす設定なら、期間によらず最後のものを使う。符号は、観測に足す向きに
// 変える。
func (b *biases) fromRecords(t gtime.Time, list *records, set func(*signalBias, float64),
	same map[gnss.System][][2]gnss.Code, other *records) (n int) {
	any := !currentAny(list, t) && (other == nil || !currentAny(other, t))
	if any && b.cfg.Bias.MaxAge <= 0 {
		return 0
	}
	find := func(s gnss.Sat, c gnss.Code) (v float64, ok bool) {
		for i := range list[s] {
			if r := &list[s][i]; r.Code[0] == c && (any || current(r, t)) {
				v, ok = r.Value, true
			}
		}
		return v, ok
	}
	for s := gnss.Sat(1); s <= gnss.MaxSat; s++ {
		if len(list[s]) == 0 {
			continue
		}
		for c := gnss.Code(1); c <= gnss.MaxCode; c++ {
			if v, ok := find(s, c); ok {
				set(&b.sat[s][c], -v)
				n++
			}
		}
		for _, p := range same[s.System()] {
			if _, ok := find(s, p[0]); ok {
				continue
			}
			if v, ok := find(s, p[1]); ok {
				set(&b.sat[s][p[0]], -v)
				n++
			}
		}
	}
	return n
}

func current(r *navstore.BiasRecord, t gtime.Time) bool {
	return r.Start.Sub(t) <= 0 && r.End.Sub(t) >= 0
}

func currentAny(list *records, t gtime.Time) bool {
	for s := range list {
		for i := range list[s] {
			if r := &list[s][i]; r.Code[0] != 0 && current(r, t) {
				return true
			}
		}
	}
	return false
}

// updateReceiver は、観測点の受信機のバイアスを選ぶ。
func (b *biases) updateReceiver(t gtime.Time, file *navstore.Biases) {
	st := file.Station[b.station]
	if st == nil || b.cfg.Bias.MaxAge < 0 {
		return
	}
	any := true
	for _, l := range st.System {
		for i := range l {
			any = any && !current(&l[i], t)
		}
	}
	for _, l := range st.Sat {
		for i := range l {
			any = any && !current(&l[i], t)
		}
	}
	if any && b.cfg.Bias.MaxAge <= 0 {
		return
	}
	if b.rcvSys == nil {
		b.rcvSys, b.rcvSat = map[gnss.System]map[gnss.Code]float64{}, map[gnss.Sat]map[gnss.Code]float64{}
	}
	for sys, l := range st.System {
		copyReceiver(b.rcvSys, sys, l, t, any)
	}
	for s, l := range st.Sat {
		copyReceiver(b.rcvSat, s, l, t, any)
	}
}

func copyReceiver[K comparable](dst map[K]map[gnss.Code]float64, key K, list []navstore.BiasRecord, t gtime.Time, any bool) {
	for i := range list {
		if r := &list[i]; r.Code[0] != 0 && (any || current(r, t)) {
			if dst[key] == nil {
				dst[key] = map[gnss.Code]float64{}
			}
			dst[key][r.Code[0]] = -r.Value
		}
	}
}

// receiver は、受信機の符号バイアスを返す。衛星ごとの値を、系ごとの値より優先する。
func (b *biases) receiver(s gnss.Sat, c gnss.Code) (float64, bool) {
	if v, ok := b.rcvSat[s][c]; ok {
		return v, true
	}
	v, ok := b.rcvSys[s.System()][c]
	return v, ok
}

// apply は、信号 c の位相 l と擬似距離 p(ともに m)にバイアスを足す。使えない値は 0 にする。
func (b *biases) apply(s gnss.Sat, c gnss.Code, l, p float64) (float64, float64) {
	v := &b.sat[s][c]
	if v.codeSource != 0 {
		p += v.code
	} else if b.policy > usePlain {
		return l, 0
	}
	if v.phaseSource != 0 {
		if b.cfg.AR.Mode != config.AROff && b.cfg.AR.Systems.Has(s.System()) {
			l += v.phase
		}
	} else if b.policy > needCode {
		return 0, p
	}
	if r, ok := b.receiver(s, c); ok {
		p += r
	} else if b.policy == needCode {
		return l, 0
	}
	return l, p
}
