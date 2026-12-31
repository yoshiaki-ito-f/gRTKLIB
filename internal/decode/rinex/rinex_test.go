package rinex

import (
	"errors"
	"fmt"
	"math"
	"strconv"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// head は、61文字目から見出しの名前を置いた行を並べる。引数は内容と名前の組。
func head(pairs ...string) string {
	var s strings.Builder
	for i := 0; i < len(pairs); i += 2 {
		fmt.Fprintf(&s, "%-60s%s\n", pairs[i], pairs[i+1])
	}
	return s.String()
}

func read(t *testing.T, s string, opt Options) *Data {
	t.Helper()
	var d Data
	if _, err := d.Read(strings.NewReader(s), opt); err != nil {
		t.Fatal(err)
	}
	return &d
}

const obs3Head = "     3.05           OBSERVATION DATA    M                   RINEX VERSION / TYPE\n"

var obs3 = obs3Head + head(
	"SITE", "MARKER NAME",
	"  1130773.4883 -4831253.5703  3994200.4626", "APPROX POSITION XYZ",
	"        1.5000        0.1000        0.2000", "ANTENNA: DELTA H/E/N",
	"G    6 C1C L1C S1C C2W L2W C2X", "SYS / # / OBS TYPES",
	"R    2 C1C L1C", "SYS / # / OBS TYPES",
	"  1 R05  1", "GLONASS SLOT / FRQ #",
	"", "END OF HEADER") +
	"> 2026 08 05 00 00  0.0000000  0  2\n" +
	"G01  21000000.123   110000000.1231         45.500    21000001.000    86000000.000    21000002.000\n" +
	"R05  22000000.000   115000000.000\n" +
	"> 2026 08 05 00 00  1.0000000  0  1\n" +
	"G01  21000100.000   110000100.0001         45.500\n" +
	"> 2026 08 05 00 00  2.0000000  0  1\n" +
	"G01  21000200.000   110000200.000          45.500\n"

func TestObservation3(t *testing.T) {
	d := read(t, obs3, Options{Receiver: gnss.Rover})
	if len(d.Obs) != 4 || d.Station.Name != "SITE" || d.Station.Delta != [3]float64{0.1, 0.2, 1.5} {
		t.Fatalf("観測 %d 件、観測点 %+v", len(d.Obs), d.Station)
	}
	if fcn := d.Nav.Params.GLOChannel[4]; fcn != 1+8 {
		t.Errorf("R05 のチャンネル %d", fcn)
	}
	want := [gnss.NumSignals]gnss.Signal{
		0:            {Code: gnss.ParseCode("1C"), Range: 21000000.123, Phase: 110000000.123, SNR: 45500, LLI: 1},
		1:            {Code: gnss.ParseCode("2W"), Range: 21000001, Phase: 86000000},
		gnss.NumFreq: {Code: gnss.ParseCode("2X"), Range: 21000002},
	}
	if o := d.Obs[0]; o.Sat.String() != "G01" || o.Signal != want {
		t.Errorf("%v %+v", o.Sat, o.Signal)
	}
}

// 間引いたエポックのスリップは、次に使うエポックに引き継ぐ。
func TestObservationThinning(t *testing.T) {
	d := read(t, obs3, Options{Interval: 2, Codes: "-SYS=G -GL1C=0.25"})
	if len(d.Obs) != 2 {
		t.Fatalf("観測 %d 件", len(d.Obs))
	}
	s := d.Obs[1].Signal[0]
	if s.LLI != gnss.LLISlip || s.Phase != 110000200.25 || s.Range != 21000200 {
		t.Errorf("%+v", s)
	}
}

func TestObservation2(t *testing.T) {
	text := "     2.11           OBSERVATION DATA    M (MIXED)           RINEX VERSION / TYPE\n" + head(
		"     6    C1    L1    P1    C2    P2    L2", "# / TYPES OF OBSERV",
		"", "END OF HEADER") +
		" 26  8  5  0  0  0.0000000  0  2G01R 2\n" +
		"  21000000.000   110000000.000    21000001.000    21000002.000    21000003.000\n" +
		"  86000000.000\n" +
		"  22000000.000   115000000.000                                                \n" +
		"\n" +
		" 26  8  5  0  0  5.0000000  6  1G01\n" + // 修正したスリップの記録
		"         1.000           1.000           1.000           1.000           1.000\n" +
		"         1.000\n" +
		"                            4  1\n" +
		head("     1    C1", "# / TYPES OF OBSERV") +
		" 26  8  5  0  0 30.0000000  0  1  3\n" +
		"  23000000.000\n"
	d := read(t, text, Options{})
	if len(d.Obs) != 3 {
		t.Fatalf("観測 %d 件: %+v", len(d.Obs), d.Obs)
	}
	g := d.Obs[0].Signal
	for _, c := range []struct {
		i    int
		code string
		r    float64
	}{{0, "1C", 21000000}, {gnss.NumFreq, "1W", 21000001}, {1, "2W", 21000003}, {gnss.NumFreq + 1, "2X", 21000002}} {
		if g[c.i].Code.String() != c.code || g[c.i].Range != c.r {
			t.Errorf("%d: %v %v、期待は %v %v", c.i, g[c.i].Code, g[c.i].Range, c.code, c.r)
		}
	}
	if r := d.Obs[1]; r.Sat.String() != "R02" || r.Signal[0].Range != 22000000 {
		t.Errorf("%v %+v", r.Sat, r.Signal[0])
	}
	if o := d.Obs[2]; o.Sat.String() != "G03" || o.Signal[0].Range != 23000000 {
		t.Errorf("%v %+v", o.Sat, o.Signal[0])
	}
}

func TestConvertType(t *testing.T) {
	for _, c := range []struct {
		ver       int
		sys       gnss.System
		in, wantC string
	}{
		{211, gnss.GPS, "C1", "C1C"}, {212, gnss.GPS, "C1", ""}, {211, gnss.GPS, "C2", "C2X"},
		{212, gnss.GPS, "C2", "C2W"}, {211, gnss.GPS, "L1", "L1W"}, {211, gnss.GLONASS, "P2", "C2P"},
		{211, gnss.Galileo, "S5", "S5X"}, {212, gnss.BeiDou, "L7", "L7X"}, {211, gnss.GPS, "C7", ""},
		{212, gnss.QZSS, "LA", "L1C"},
	} {
		if got := convertType(c.ver, c.sys, c.in); got != c.wantC {
			t.Errorf("%d %v %s = %q、期待は %q", c.ver, c.sys, c.in, got, c.wantC)
		}
	}
}

// navRecord は、first を先頭行とし、残りの値を4個ずつ並べる。
func navRecord(first string, v ...float64) string {
	s := first
	put := func(x float64) { s += strings.Replace(fmt.Sprintf("%19.12E", x), "E", "D", 1) }
	for i, x := range v {
		if i >= 3 && (i-3)%4 == 0 {
			s += "\n    "
		}
		put(x)
	}
	return s + "\n"
}

func seq(n int, set map[int]float64) []float64 {
	v := make([]float64, n)
	for i := range v {
		v[i] = float64(i)
	}
	for i, x := range set {
		v[i] = x
	}
	return v
}

func TestNavigation3(t *testing.T) {
	keplerian := map[int]float64{10: 5153.5, 11: 259200, 21: 2430, 23: 2, 24: 0, 25: -1e-8, 27: 252018, 28: 4}
	text := "     3.05           N: GNSS NAV DATA    M: MIXED            RINEX VERSION / TYPE\n" + head(
		"GPSA   0.1000D-07  0.2000D-07  0.3000D-07  0.4000D-07", "IONOSPHERIC CORR",
		"GAUT  0.1000000000D-08 0.200000000D-14 259200 2430", "TIME SYSTEM CORR",
		"    18    18  1929     7", "LEAP SECONDS",
		"", "END OF HEADER") +
		navRecord("G01 2026 08 05 00 00 00", seq(31, keplerian)...) +
		navRecord("E02 2026 08 05 00 00 00", seq(31, map[int]float64{10: 5440, 11: 259200, 20: 258, 21: 2430, 23: 3.12, 27: 259800})...) +
		navRecord("C07 2026 08 05 00 00 00", seq(31, map[int]float64{10: 6493, 11: 259200, 21: 1074, 23: 2, 27: 259200})...) +
		navRecord("R05 2026 08 05 00 15 00", seq(19, map[int]float64{2: 259200, 6: 1, 10: 255, 18: 1})...)
	d := read(t, text, Options{})
	n := &d.Nav
	if len(n.Eph) != 3 || len(n.GLO) != 1 {
		t.Fatalf("暦 %d 件、GLONASS %d 件", len(n.Eph), len(n.GLO))
	}
	toe := gtime.Date(2026, 8, 5, 0, 0, 0)
	if e := n.Eph[0]; e.Toe != toe || e.Ttr != toe.Add(-7182) || e.A != 5153.5*5153.5 || e.TGD[0] != -1e-8 || e.Fit != 4 {
		t.Errorf("G01 %+v", e)
	}
	if e := n.Eph[1]; e.Type != 1 || e.SVA != 106 || e.Toe != toe {
		t.Errorf("E02 %+v", e)
	}
	if e := n.Eph[2]; e.Toe != toe.Add(14) || e.Toc != toe.Add(14) || e.Type != 0 {
		t.Errorf("C07 %+v", e)
	}
	if g := n.GLO[0]; g.FCN != -1 || g.SVH != 3 || g.Toe != toe.Add(900+18) || g.Pos[0] != 3000 || g.IODE != 13 {
		t.Errorf("R05 %+v", g)
	}
	if p := n.Params; p.Iono.GPS[1] != 2e-8 || p.UTC.Galileo[3] != 2430 || p.UTC.GPS[4] != 18 {
		t.Errorf("%+v", p)
	}
}

func TestNavigation2And4(t *testing.T) {
	d := read(t, "     2.11           N: GPS NAV DATA                         RINEX VERSION / TYPE\n"+
		head("", "END OF HEADER")+
		strings.ReplaceAll(navRecord(" 1 26  8  5  0  0  0.0", seq(31, map[int]float64{11: 259200, 21: 2430})...), "\n    ", "\n   "), Options{})
	if len(d.Nav.Eph) != 1 || d.Nav.Eph[0].Sat.String() != "G01" || d.Nav.Eph[0].IODE != 3 {
		t.Errorf("版2 %+v", d.Nav.Eph)
	}
	d = read(t, "     4.00           NAVIGATION DATA     M                   RINEX VERSION / TYPE\n"+
		head("", "END OF HEADER")+
		"> EPH G01 CNAV\n"+navRecord("G01 2026 08 05 00 00 00", seq(35, nil)...)+
		"> EPH G02 LNAV\n"+navRecord("G02 2026 08 05 00 00 00", seq(31, map[int]float64{11: 259200, 21: 2430})...)+
		"> STO C19 D1D2\n    2026 08 05 00 00 00 BDUT\n"+navRecord("    ", 100, 1, 2, 3)+
		"> ION J02 LNAV\n"+navRecord("    2026 08 05 00 00 00", 1, 2, 3, 4, 5, 6, 7, 8, 0, 0, 0), Options{})
	if len(d.Nav.Eph) != 1 || d.Nav.Eph[0].Sat.String() != "G02" {
		t.Errorf("版4 %+v", d.Nav.Eph)
	}
	if p := d.Nav.Params; p.Iono.QZSS != [8]float64{1, 2, 3, 4, 5, 6, 7, 8} || p.UTC.BeiDou != [9]float64{1, 2, 100, 1074} {
		t.Errorf("版4 %+v", p)
	}
}

func TestClock(t *testing.T) {
	for _, text := range []string{
		"     3.00           C                   M                   RINEX VERSION / TYPE\n" + head("", "END OF HEADER") +
			"AR GODE 2026 08 05 00 00  0.000000  1    0.100000000000E-06\n" +
			"AS G01  2026 08 05 00 00  0.000000  2    0.123456789012E-03  0.500000000000E-10\n" +
			"AS G02  2026 08 05 00 00  0.000000  1   -0.200000000000E-03\n" +
			"AS G01  2026 08 05 00 00 30.000000  1    0.300000000000E-03\n",
		"     3.04            C                    M                 RINEX VERSION / TYPE\n" + head("", "END OF HEADER") +
			"AS G01       2026 08 05 00 00  0.000000  2   0.123456789012E-03  0.500000000000E-10\n" +
			"AS G02       2026 08 05 00 00  0.000000  1   -0.200000000000E-03\n" +
			"AS G01       2026 08 05 00 00 30.000000  1   0.300000000000E-03\n",
	} {
		d := read(t, text, Options{})
		if len(d.Clocks) != 2 {
			t.Fatalf("時刻 %d 個", len(d.Clocks))
		}
		c := d.Clocks[0]
		if c.Bias[1] != 0.123456789012e-3 || c.Sigma[1] != 0.5e-10 || c.Bias[2] != -0.2e-3 || d.Clocks[1].Bias[1] != 0.3e-3 {
			t.Errorf("%v %v %v %v", c.Bias[1], c.Sigma[1], c.Bias[2], d.Clocks[1].Bias[1])
		}
	}
}

func TestNotRINEX(t *testing.T) {
	for _, s := range []string{"", "abc\n", strings.Repeat(strings.Repeat("x", 80)+"\n", 2000), obs3Head} {
		var d Data
		if _, err := d.Read(strings.NewReader(s), Options{}); !errors.Is(err, ErrFormat) {
			t.Errorf("%.10q: %v", s, err)
		}
	}
}

func TestParseFloat(t *testing.T) {
	for s, want := range map[string]float64{
		" 12.5  ": 12.5, "-0.5D-03": -0.5e-3, "1.2x": 1.2, "": 0, "   ": 0, "abc": 0, ".5": 0.5, "3.": 3,
		"1e400": math.Inf(1), "1E": 1, "0.123456789012345678901E+05": 0.123456789012345678901e5,
	} {
		if got, _ := parseFloat([]byte(s)); got != want {
			t.Errorf("%q = %v、期待は %v", s, got, want)
		}
	}
	for _, s := range []string{"-0.195312500000D-02", "0.515371528816E+04", "9007199254740993", "123456789.123", "4.9406564584124654e-324"} {
		want, _ := strconv.ParseFloat(strings.Replace(s, "D", "E", 1), 64)
		if got, _ := parseFloat([]byte(s)); got != want {
			t.Errorf("%q = %v、期待は %v", s, got, want)
		}
	}
}

func FuzzRead(f *testing.F) {
	f.Add(obs3)
	f.Add("     2.11           OBSERVATION DATA    M (MIXED)           RINEX VERSION / TYPE\n" +
		head("     2    C1    P1", "# / TYPES OF OBSERV", "", "END OF HEADER") +
		" 26  8  5  0  0  0.0000000  0  2G01R 2\n  21000000.000\n  21000000.000\n")
	f.Add("     4.00           NAVIGATION DATA     M                   RINEX VERSION / TYPE\n" + head("", "END OF HEADER") +
		"> EPH R05 FDMA\n" + navRecord("R05 2026 08 05 00 00 00", seq(19, nil)...))
	f.Add("     3.04            C                    M                 RINEX VERSION / TYPE\n" + head("", "END OF HEADER") +
		"AS G01       2026 08 05 00 00  0.000000  2   0.123456789012E-03\n")
	f.Fuzz(func(t *testing.T, s string) {
		var d Data
		_, _ = d.Read(strings.NewReader(s), Options{Interval: 30, Codes: "-GL1C=0.25"})
		gnss.SortObservations(d.Obs)
		d.Nav.Sort()
	})
}
