package ppp

import (
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

func code(s string) gnss.Code { return gnss.ParseCode(s) }

func sat(s string) gnss.Sat {
	v, err := gnss.ParseSat(s)
	if err != nil {
		panic(err)
	}
	return v
}

// ssrStore は、G01 と E01 のバイアスを持つ SSR を作る。
func ssrStore(v navstore.Vendor) *navstore.Store {
	nav := navstore.New()
	for s, c := range map[string]string{"G01": "5X", "E01": "1X"} {
		ssr := &navstore.SSR{Vendor: v}
		for i := range ssr.Time {
			ssr.Time[i] = enginetest.T0
		}
		ssr.Bias[code(c)] = navstore.SignalBias{HasCode: true, HasPhase: true, Code: 1.5, Phase: 0.25}
		if !nav.PutSSR(navstore.Main, sat(s), ssr, enginetest.T0) {
			panic("保管できません")
		}
	}
	return nav
}

func TestBiasSSR(t *testing.T) {
	c := settings()
	c.AR.Mode = config.ARContinuous
	b := newBiases(c, "")
	b.update(enginetest.T0.Add(30), ssrStore(navstore.VendorL6), navstore.Main, config.EphSSRAPC)
	if v := b.sat[sat("G01")][code("5Q")]; v.code != 1.5 || v.phase != 0.25 || v.codeSource != sourceL6 { // 5Q が無ければ 5X を使う
		t.Errorf("G01 5Q %+v", v)
	}
	// L6E のバイアスを使う間は、バイアスの無い信号を使わない。
	if l, p := b.apply(sat("E01"), code("1C"), 10, 20); l != 10.25 || p != 21.5 {
		t.Errorf("E01 1C %v %v", l, p)
	}
	if l, p := b.apply(sat("E01"), code("5Q"), 10, 20); l != 10 || p != 0 {
		t.Errorf("E01 5Q %v %v", l, p)
	}
	// 供給が途切れても値を残すが、バイアスの無い信号も使うようになる。
	b.update(enginetest.T0.Add(100), ssrStore(navstore.VendorL6), navstore.Main, config.EphSSRAPC)
	if _, p := b.apply(sat("E01"), code("1C"), 10, 20); p != 21.5 {
		t.Errorf("古い SSR %v", p)
	}
	if _, p := b.apply(sat("E01"), code("5Q"), 10, 20); p != 20 {
		t.Errorf("バイアスの無い信号 %v", p)
	}

	r := newBiases(c, "")
	r.update(enginetest.T0, ssrStore(navstore.VendorRTCM), navstore.Main, config.EphSSRAPC)
	if v := r.sat[sat("G01")][code("5I")]; v.code != 1.5 || v.phase != -0.25 || v.codeSource != sourceRTCM {
		t.Errorf("RTCM %+v", v)
	}
	r = newBiases(c, "")
	if r.update(enginetest.T0, ssrStore(navstore.VendorL6), navstore.Main, config.EphBroadcast); r.sat[sat("G01")][code("5Q")].codeSource != 0 {
		t.Error("放送暦で SSR のバイアスを使っています")
	}
}

func TestBiasFile(t *testing.T) {
	rec := func(c string, from, to, v float64) navstore.BiasRecord {
		return navstore.BiasRecord{Kind: navstore.BiasOSB, Start: enginetest.T0.Add(from), End: enginetest.T0.Add(to), Code: [2]gnss.Code{code(c)}, Value: v}
	}
	f := new(navstore.Biases)
	f.Code[sat("G01")] = []navstore.BiasRecord{rec("1C", 0, 100, 1), rec("1C", 100, 200, 2)}
	f.Phase[sat("G01")] = []navstore.BiasRecord{rec("1W", 0, 100, 0.5)}
	f.DCB[sat("G02")].P1C1 = 3
	f.Station = map[string]*navstore.StationBias{"SITE": {
		System: map[gnss.System][]navstore.BiasRecord{gnss.GPS: {rec("1C", 0, 100, 4)}},
		Sat:    map[gnss.Sat][]navstore.BiasRecord{sat("G03"): {rec("1C", 0, 100, 5)}}}}
	nav := navstore.New()
	nav.PutBiases(f)
	c := settings()
	c.Bias.MaxAge = 0
	at := func(sec float64) *biases {
		b := newBiases(c, "SITE")
		b.update(enginetest.T0.Add(sec), nav, navstore.Main, config.EphPrecise)
		return b
	}
	b := at(50)
	if v := b.sat[sat("G01")][code("1C")]; v.code != -1 || v.phase != -0.5 { // 1C の位相は 1W で代える
		t.Errorf("%+v", v)
	}
	if v := b.sat[sat("G02")][code("1C")]; v.codeSource != 0 { // BIAS-SINEX があれば DCB は使わない
		t.Errorf("DCB %+v", v)
	}
	if v, _ := b.receiver(sat("G01"), code("1C")); v != -4 {
		t.Errorf("系ごとの受信機バイアス %v", v)
	}
	if v, _ := b.receiver(sat("G03"), code("1C")); v != -5 {
		t.Errorf("衛星ごとの受信機バイアス %v", v)
	}
	if v := at(150).sat[sat("G01")][code("1C")]; v.code != -2 {
		t.Errorf("次の期間 %+v", v)
	}
	if b := at(500); b.sat[sat("G01")][code("1C")].codeSource != 0 || b.sat[sat("G02")][code("1C")].code != 3 {
		t.Error("期限の切れたバイアスを使っているか、DCB に切り替えていません")
	}
	c.Bias.MaxAge = 600
	if b := at(500); b.sat[sat("G01")][code("1C")].code != -2 {
		t.Error("期限を延ばしたバイアスを使っていません")
	}
}

func TestIonoConstraint(t *testing.T) {
	g := sat("G05")
	area := func(id int, lat float64, circle bool, span [2]float64, c00 float64) *navstore.Region {
		r := &navstore.Region{ID: id, NumAreas: 1}
		r.Areas[0] = &navstore.Area{Valid: true, Circle: circle, Type: 3, Ref: [2]float64{lat, 140}, Span: span,
			Sats: []navstore.STEC{{Sat: g, Time: enginetest.T0, SQI: 1, Coef: [6]float64{c00, 1, 0, 0, 2, 3}}}}
		return r
	}
	nav := navstore.New()
	nav.PutRegion(area(1, 37.25, false, [2]float64{2, 2}, 10))
	nav.PutRegion(area(2, 38.24, true, [2]float64{1, 0}, 99)) // 近いが、半径 1 km の外
	c := newIonoConstraint(settings())
	c.update(site.ECEF(), nav)
	const dlon = 0.84
	want := 40.31e16 / (gnss.FreqL1 * gnss.FreqL1) * (10 + 1 + 2 + 3*dlon*dlon)
	if p := c.sat[g]; p.delay-want > 1e-9 || want-p.delay > 1e-9 || p.std != 2.5e-4 {
		t.Errorf("%+v、正解は %g", p, want)
	}
	c.update(coord.Geodetic{}.ECEF(), nav)
	if c.sat[g].time.IsZero() {
		t.Error("区域の外に出たときに、前の値を消しています")
	}

	c.last = solution.Cov{1, 1, 1}
	if !c.converged(site.ECEF()) {
		t.Error("収束を認めません")
	}
	if c.last[0], c.last[1] = 9, 9; c.converged(site.ECEF()) {
		t.Error("収束していないのに認めています")
	}
}
