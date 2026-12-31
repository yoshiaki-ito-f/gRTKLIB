package model

import (
	"fmt"
	"math"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

var t0 = gtime.Date(2026, 8, 5, 0, 0, 0)

func near(t *testing.T, what string, got, want, tol float64) {
	t.Helper()
	if !(math.Abs(got-want) <= tol) {
		t.Errorf("%s = %.12g、正解は %.12g", what, got, want)
	}
}

// line は、60桁目から見出しの付く行を作る。
func line(body, label string) string { return fmt.Sprintf("%-60s%s\n", body, label) }

func antex() string {
	var b strings.Builder
	block := func(name, serial, valid string, freqs ...string) {
		b.WriteString(line("", "START OF ANTENNA") + line(fmt.Sprintf("%-20s%-20s", name, serial), "TYPE / SERIAL NO"))
		b.WriteString(line("     5.0", "DAZI") + line("     0.0  10.0   5.0", "ZEN1 / ZEN2 / DZEN") + valid)
		for i, f := range freqs {
			k := float64(i + 1)
			b.WriteString(line("   "+f, "START OF FREQUENCY") + line(fmt.Sprintf("%10.2f%10.2f%10.2f", k, 2*k, 100*k), "NORTH / EAST / UP"))
			fmt.Fprintf(&b, "   NOAZI%8.2f%8.2f%8.2f\n     0.0    9.00    9.00    9.00\n", k, 2*k, 4*k)
			b.WriteString(line("   "+f, "END OF FREQUENCY"))
		}
		b.WriteString(line("", "END OF ANTENNA"))
	}
	block("BLOCK IIA", "G01", line("  2000     1     1     0     0    0.0000000", "VALID FROM")+
		line("  2010     1     1     0     0    0.0000000", "VALID UNTIL"), "G01", "G02")
	block("BLOCK IIF", "G01", line("  2010     1     2     0     0    0.0000000", "VALID FROM"), "G01", "G02")
	block("TESTANT.00      NONE", "", "", "G01", "G02", "R01")
	block("TESTANT.00      SCIS", "", "", "G01", "G02")
	return b.String()
}

func TestANTEX(t *testing.T) {
	l, err := ReadANTEX(strings.NewReader(antex()))
	if err != nil || len(l) != 4 {
		t.Fatal(len(l), err)
	}
	g01, _ := gnss.ParseSat("G01")
	a := l.Satellite(g01, t0)
	if a == nil || a.Type != "BLOCK IIF" || l.Satellite(g01, gtime.Date(1999, 1, 1, 0, 0, 0)) != nil || l.Satellite(g01+1, t0) != nil {
		t.Fatalf("%+v", a)
	}
	near(t, "X", a.Offset[0][0], 1e-3, 1e-15) // 衛星は書かれた順のまま
	near(t, "L5", a.Offset[2][2], 0.2, 1e-15) // BLOCK IIF の L5 は L2 で補う
	d := a.SatelliteDelay(7.5 * coord.Deg)
	near(t, "天底角 7.5 度", d[0], 3e-3, 1e-15)
	near(t, "範囲の外", a.SatelliteDelay(1)[1], 8e-3, 1e-15)

	r := l.Receiver("TESTANT.00      SCIS")
	if r == nil || r != l[3] || l.Receiver("TESTANT.00 XXXX") != l[2] || l.Receiver("NOANT") != nil || l.Receiver(" ") != nil {
		t.Fatalf("受信機アンテナ %+v", r)
	}
	up := coord.AzEl{El: math.Pi / 2}
	near(t, "真上", r.ReceiverDelay(coord.ENU{0, 0, 1}, up, true)[0], -1.1+1e-3, 1e-15)
	near(t, "真上、位相特性なし", r.ReceiverDelay(coord.ENU{}, up, false)[1], -0.2, 1e-15)
	north := coord.AzEl{} // 北の地平線
	near(t, "北", r.ReceiverDelay(coord.ENU{}, north, false)[0], -1e-3, 1e-15)
	near(t, "東", r.ReceiverDelay(coord.ENU{}, coord.AzEl{Az: math.Pi / 2}, false)[0], -2e-3, 1e-15)
}

func TestNGS(t *testing.T) {
	ten := func(v float64) string { return strings.Repeat(fmt.Sprintf("%6.1f", v), 10) + "\n" }
	s := "TESTANT NONE     test\n  1.0  2.0 100.0\n" + ten(3) + ten(4) + "  5.0  6.0 120.0\n" + ten(7) + ten(8)
	l, err := ReadNGS(strings.NewReader(s))
	if err != nil || len(l) != 1 {
		t.Fatal(len(l), err)
	}
	d := l[0].ReceiverDelay(coord.ENU{}, coord.AzEl{El: math.Pi / 2}, true)
	near(t, "L1", d[0], -0.1+3e-3, 1e-15)
	near(t, "L2", d[1], -0.12+7e-3, 1e-15)
	near(t, "東", l[0].Offset[0][0], 2e-3, 1e-15)
	if v := l[0].variation(0, 90); v != 0.004 {
		t.Errorf("天頂角 90 度: %g", v)
	}
}

// ionex は、時刻ごとに一様な地図(TECU の10倍)を作る。
func ionex(tec ...int) string {
	var b strings.Builder
	b.WriteString(line("  6371.0", "BASE RADIUS") + line("   450.0 450.0   0.0", "HGT1 / HGT2 / DHGT") +
		line("    80.0 -80.0 -40.0", "LAT1 / LAT2 / DLAT") + line("  -180.0 180.0  20.0", "LON1 / LON2 / DLON") +
		line("    -1", "EXPONENT") + line("DIFFERENTIAL CODE BIASES", "START OF AUX DATA") +
		line("   G05     1.000     0.010", "PRN / BIAS / RMS") + line("", "END OF AUX DATA") + line("", "END OF HEADER"))
	for _, kind := range []string{"TEC", "RMS"} {
		for h, v := range tec {
			if kind == "RMS" {
				v = 10
			}
			b.WriteString(line("     1", "START OF "+kind+" MAP") + line(fmt.Sprintf("  2026     8     5%6d     0     0", 2*h), "EPOCH OF CURRENT MAP"))
			for lat := 80.0; lat >= -80; lat -= 40 {
				b.WriteString(line(fmt.Sprintf("  %6.1f-180.0 180.0  20.0 450.0", lat), "LAT/LON1/LON2/DLON/H"))
				b.WriteString(strings.Repeat(fmt.Sprintf("%5d", v), 16) + "\n" + strings.Repeat(fmt.Sprintf("%5d", v), 3) + "\n")
			}
			b.WriteString(line("     1", "END OF "+kind+" MAP"))
		}
	}
	return b.String()
}

func TestTECMaps(t *testing.T) {
	var m TECMaps
	if _, _, ok := m.Span(); ok {
		t.Error("空の地図に期間があります")
	}
	if err := m.Read(strings.NewReader(ionex(100, 300, 9999))); err != nil {
		t.Fatal(err)
	}
	a, b, ok := m.Span()
	if !ok || a.Sub(t0) != 0 || b.Sub(t0) != 4*3600 {
		t.Errorf("期間 %v %v", a, b)
	}
	g05, _ := gnss.ParseSat("G05")
	near(t, "DCB", m.DCB[g05], 1e-9*coord.C, 1e-12)
	pos, up := coord.Geodetic{Lat: 35 * coord.Deg, Lon: 139 * coord.Deg}, coord.AzEl{El: math.Pi / 2}
	tecu := 40.3e16 / gnss.FreqL1 / gnss.FreqL1
	d, v, _ := m.Delay(t0.Add(1800), pos, up)
	near(t, "遅延", d, 15*tecu, 1e-9) // 10 と 30 TECU を 3:1 で混ぜる
	near(t, "分散", v, tecu*tecu, 1e-9)
	if d, _, ok = m.Delay(t0.Add(3*3600), pos, up); !ok { // 値の無い地図は使わない
		t.Error("片方の地図だけで求められません")
	}
	near(t, "片方の地図", d, 30*tecu, 1e-9)
	for _, dt := range []float64{-1, 4 * 3600} {
		if _, _, ok := m.Delay(t0.Add(dt), pos, up); ok {
			t.Errorf("%g 秒: 期間の外です", dt)
		}
	}
	if _, v, ok := m.Delay(t0, pos, coord.AzEl{El: -0.1}); !ok || v != 900 {
		t.Error("地平線の下")
	}
}

func TestEarthRotation(t *testing.T) {
	var e EarthRotation
	if e.At(t0) != (coord.ERP{}) {
		t.Error("空なら 0")
	}
	// MJD 61257 は 2026/08/05 0時(UTC)
	s := "version 2\n61258.00 200000 400000 -300000 2000 0 0 0 0 0 0 0 0 0\n61257.00 100000 300000 -100000 1000 0 0 0 0 0 0 0 10 20\n"
	if err := e.Read(strings.NewReader(s)); err != nil {
		t.Fatal(err)
	}
	utc := gtime.UTCToGPS(t0)
	if a, b, ok := e.Span(); !ok || math.Abs(a.Sub(utc)) > 1e-5 || math.Abs(b.Sub(utc)-86400) > 1e-5 {
		t.Errorf("期間 %v %v", a, b)
	}
	const sec = coord.Deg / 3600
	m := e.At(utc.Add(43200))
	near(t, "XP", m.XP, 0.15*sec, 1e-18)
	near(t, "UT1", m.UT1UTC, -0.02, 1e-14)
	near(t, "LOD", m.LOD, 1.5e-4, 1e-16)
	m = e.At(utc.Add(-86400))
	near(t, "前への外挿 YP", m.YP, (0.3-20e-6)*sec, 1e-18)
	near(t, "前への外挿 UT1", m.UT1UTC, -0.01+1e-4, 1e-14)
	near(t, "後への外挿 UT1", e.At(utc.Add(2*86400)).UT1UTC, -0.03-2e-4, 1e-14)
}

func FuzzReaders(f *testing.F) {
	f.Add(antex())
	f.Add(ionex(100))
	f.Add("ANT\n 1 2 3\n")
	f.Fuzz(func(_ *testing.T, s string) {
		l, _ := ReadANTEX(strings.NewReader(s))
		n, _ := ReadNGS(strings.NewReader(s))
		for _, a := range append(l, n...) {
			a.SatelliteDelay(0.1)
			a.ReceiverDelay(coord.ENU{}, coord.AzEl{El: 1}, true)
		}
		var m TECMaps
		_ = m.Read(strings.NewReader(s))
		m.Delay(t0.Add(1), coord.Geodetic{Lat: 0.6, Lon: 2}, coord.AzEl{El: 1})
		var e EarthRotation
		_ = e.Read(strings.NewReader(s))
		e.At(t0)
	})
}

// gsi は、国土地理院の GSI_PCV.TXT の書式の小さなファイル。
const gsi = "FILE=GSI_PCV.TXT VERSION=00006 LAST_UPDATE=25/03/14\r\n\r\n" +
	"ANTENNA ID        DESCRIPTION                  DATA SOURCE (# OF TESTS) YR/MO/DY\r\n" +
	"                                                             |AVE = # in average\r\n" +
	" [north]  [ east]  [  up ]                                   | L1 Offset (mm)\r\n" +
	" [90]  [85]  [80]  [75]  [70]  [65]  [60]  [55]  [50]  [45]  | L1 Phase at\r\n\r\n" +
	"TESTCR.G5       GSI GSI TST Choke Ring                        NGS (  3) 11/05/31\r\n" +
	"      -0.5      -0.2     115.5\r\n" +
	"   0.0  -0.3  -0.6  -0.9  -1.1  -1.2  -1.4  -1.4  -1.5  -1.4\r\n" +
	"  -1.4  -1.3  -1.2  -1.1  -1.0  -1.0  -1.1   0.0   0.0\r\n" +
	"      -0.6       0.3     127.6\r\n" +
	"   0.0   0.0  -0.1  -0.1  -0.2  -0.3  -0.3  -0.4  -0.4  -0.5\r\n" +
	"  -0.5  -0.5  -0.5  -0.4  -0.3  -0.1   0.2   0.0   0.0\r\n" +
	"TESTCR.G5       GSI3GSI TST Choke Ring                        GSI (  2) 24/12/20\r\n" +
	"       0.0       2.8     114.3\r\n" +
	"   0.0   0.2   0.5   0.7   0.8   0.8   0.8   0.8   0.9   0.9\r\n" +
	"   0.8   0.7   0.7   0.9   0.8   0.1  -1.5  -3.1  -3.7\r\n" +
	"      -1.2       1.4     124.7\r\n" +
	"   2.3   2.1   1.6   1.4   1.4   1.2   0.7   0.4   0.1  -0.1\r\n" +
	"   0.0   0.2   0.4   0.8   1.3   1.2  -0.5  -3.2  -4.5\r\n"

func TestReadAntennas(t *testing.T) {
	l, err := ReadAntennas(strings.NewReader(gsi))
	if err != nil || len(l) != 2 {
		t.Fatal(len(l), err)
	}
	a := l.Receiver("TESTCR.G5       GSI3")
	if a != l[1] || l.Receiver("TESTCR.G5       GSI ") != l[0] || a.Type != "TESTCR.G5       GSI3" {
		t.Fatalf("%q", a.Type)
	}
	if a.Offset[0] != [3]float64{0.0028, 0, 0.1143} || a.Offset[1] != [3]float64{0.0014, -0.0012, 0.1247} {
		t.Errorf("位置 %v", a.Offset[:2])
	}
	near(t, "L1 仰角 45 度", a.variation(0, 45), 0.9e-3, 1e-15)
	near(t, "L1 仰角 2.5 度", a.variation(0, 87.5), -3.4e-3, 1e-15)
	near(t, "L2 仰角 0 度", a.variation(1, 90), -4.5e-3, 1e-15)
	near(t, "L5 は L2 の値", a.variation(2, 90), -4.5e-3, 1e-15)

	s := line("     1.4            M", "ANTEX VERSION / SYST") + antex()
	want, _ := ReadANTEX(strings.NewReader(s))
	if l, err = ReadAntennas(strings.NewReader(s)); err != nil || len(l) == 0 || len(l) != len(want) {
		t.Errorf("ANTEX: %d 基、%v", len(l), err)
	}
	if l, err = ReadAntennas(strings.NewReader("")); err != nil || len(l) != 0 {
		t.Errorf("空のファイル: %d 基、%v", len(l), err)
	}
}

func TestGlobalMapping(t *testing.T) {
	// GMF.F の見出しにある検算用の値。MJD 55055 は 2009/08/12 0時。
	at := gtime.Date(2009, 8, 12, 0, 0, 0)
	pos := coord.Geodetic{Lat: 0.6708665767, Lon: -1.393397187, H: 844.715 + 30}
	d, w := GlobalMapping(at, pos, 30, coord.AzEl{El: math.Pi/2 - 1.278564131})
	near(t, "乾燥分", d, 3.425245519339138678, 1e-13)
	near(t, "湿潤分", w, 3.449589116182419257, 1e-13)

	for _, lat := range []float64{-90, -35, 0, 90} { // 天頂では 1、低仰角では Niell に近い
		p := coord.Geodetic{Lat: lat * coord.Deg, Lon: 2}
		d, w = GlobalMapping(at, p, 0, coord.AzEl{El: math.Pi / 2})
		near(t, "天頂の乾燥分", d, 1, 1e-14)
		near(t, "天頂の湿潤分", w, 1, 1e-14)
		low := coord.AzEl{El: 10 * coord.Deg}
		d, w = GlobalMapping(at, p, 0, low)
		nd, nw := TroposphereMapping(at, p, low)
		near(t, "低仰角の乾燥分", d, nd, 0.03)
		near(t, "低仰角の湿潤分", w, nw, 0.03)
	}
	if d, w = GlobalMapping(at, pos, 0, coord.AzEl{}); d != 0 || w != 0 {
		t.Errorf("仰角 0 度: %g %g", d, w)
	}
}
