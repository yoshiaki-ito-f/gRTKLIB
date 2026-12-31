package model

import (
	"math"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

var sendai = coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}

// TestTide の正解は、MALIB の tidedisp の値。
func TestTide(t *testing.T) {
	var ocean OceanLoading
	for i := range 66 {
		if i%6 < 3 {
			ocean[i/6][i%6] = 0.001 * float64(i%6+1) * float64(11-i/6)
		} else {
			ocean[i/6][i%6] = float64(i*7%360) - 180
		}
	}
	erp := coord.ERP{XP: 1e-6, YP: 2e-6, UT1UTC: -0.1}
	for _, x := range []struct {
		name string
		opt  TideOptions
		want coord.ECEF
	}{
		{"固体", TideOptions{}, coord.ECEF{0.009591261672, -0.01865400648, -0.03959933615}},
		{"固体、永久変形なし", TideOptions{ZeroTide: true}, coord.ECEF{0.01593183007, -0.02381788111, -0.01554616202}},
		{"海洋", TideOptions{Ocean: &ocean}, coord.ECEF{0.0007625657144, 0.01599164042, -0.06046592586}},
		{"固体、ERP", TideOptions{ERP: erp}, coord.ECEF{0.009591527303, -0.01865412881, -0.03959920412}},
		{"極", TideOptions{ERP: erp, Pole: true}, coord.ECEF{0.009286639709, -0.01792626225, -0.03897431176}},
		{"すべて", TideOptions{ERP: erp, Pole: true, Ocean: &ocean}, coord.ECEF{0.0004578238669, 0.01671992389, -0.05984115711}},
	} {
		got := Tide(gtime.Date(2026, 8, 5, 3, 4, 5), sendai.ECEF(), &x.opt)
		if got.Sub(x.want).Norm() > 1e-10 {
			t.Errorf("%s: %v、正解は %v", x.name, got, x.want)
		}
	}
	if d := Tide(t0, coord.ECEF{}, &TideOptions{Pole: true}); d != (coord.ECEF{}) {
		t.Errorf("位置が無いとき %v", d)
	}
}

func TestReadBLQ(t *testing.T) {
	block := func(name string, k string) string {
		row := strings.Repeat("  ."+k, 11) + "\n"
		return "$$ 注釈\n  " + name + "\n$$\n" + strings.Repeat(row, 6)
	}
	file := block("AAAA", "00100") + block("mizu 21702M002", "00200")
	o, err := ReadBLQ(strings.NewReader(file), "MIZU")
	if err != nil || o == nil || o[0][0] != 0.002 || o[10][5] != 0.002 {
		t.Fatalf("%v %v", o, err)
	}
	if o, err = ReadBLQ(strings.NewReader(file), "NONE"); o != nil || err != nil {
		t.Errorf("無い観測点: %v %v", o, err)
	}
	if o, err = ReadBLQ(strings.NewReader(file), ""); o != nil || err != nil {
		t.Errorf("空の名前: %v %v", o, err)
	}
}

// TestZenithDelay の正解は、MALIB の sbstropcorr の値。
func TestZenithDelay(t *testing.T) {
	when := gtime.Date(2026, 8, 5, 3, 4, 5)
	for _, x := range []struct{ lat, h, want float64 }{{38.25, 150, 2.47751940587}, {-60, 2000, 1.77997988699}, {5, 2000, 1.94664257582}} {
		near(t, "天頂遅延", ZenithDelay(when, coord.Geodetic{Lat: x.lat * coord.Deg, H: x.h}), x.want, 1e-10)
	}
}

func TestAttitude(t *testing.T) {
	sat, vel, sun := coord.ECEF{26560e3, 0, 0}, coord.ECEF{0, 2000, 3200}, coord.ECEF{1e10, 1.4e11, 3e10}
	a, ok := NominalAttitude(sat, vel, sun)
	if !ok {
		t.Fatal("姿勢が決まりません")
	}
	// Z 軸は地心を向き、Y 軸は太陽の方向に直交する。
	z := [3]float64{-1, 0, 0}
	near(t, "X・Z", a.X[0]*z[0], 0, 1e-12)
	near(t, "Y・Z", a.Y[0]*z[0], 0, 1e-12)
	near(t, "X・Y", a.X[0]*a.Y[0]+a.X[1]*a.Y[1]+a.X[2]*a.Y[2], 0, 1e-12)
	near(t, "Y・太陽", (a.Y[0]*sun[0]+a.Y[1]*sun[1]+a.Y[2]*sun[2])/sun.Norm(), 0, 1e-12)
	if _, ok = NominalAttitude(coord.ECEF{}, vel, sun); ok {
		t.Error("衛星の位置が無いのに姿勢が決まりました")
	}

	if Eclipsed(sat, sun) || !Eclipsed(coord.ECEF{-26560e3, 0, 0}, coord.ECEF{1.5e11, 0, 0}) || Eclipsed(coord.ECEF{-26560e3, 0, 0}, coord.ECEF{0, 1.5e11, 0}) {
		t.Error("食の判定が違います")
	}
	if n, ok := NadirAngle(sat, coord.ECEF{6378e3, 0, 0}); !ok || n > 1e-9 {
		t.Errorf("天底角 %g", n)
	}
}

// TestPhaseWindup は、衛星が視線の周りに1回転すると、位相が1周変わることを確かめる。
func TestPhaseWindup(t *testing.T) {
	rcv := coord.Geodetic{}.ECEF() // 赤道。真上に衛星がある
	sat := coord.ECEF{26560e3, 0, 0}
	at := func(deg float64) *Attitude {
		s, c := math.Sincos(deg * coord.Deg)
		return &Attitude{X: [3]float64{0, c, s}, Y: [3]float64{0, s, -c}}
	}
	first, ok := PhaseWindup(sat, rcv, at(0), 0)
	if !ok {
		t.Fatal()
	}
	last := first
	for d := 10.0; d <= 360; d += 10 {
		next, _ := PhaseWindup(sat, rcv, at(d), last)
		near(t, "10度の変化", math.Abs(next-last), 10.0/360, 1e-6)
		last = next
	}
	near(t, "1回転の変化", math.Abs(last-first), 1, 1e-6)
	if v, ok := PhaseWindup(rcv, rcv, at(0), 0.3); ok || v != 0.3 {
		t.Error("方向が決まらないとき", v, ok)
	}
}
