package bias

import (
	"fmt"
	"math"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

func near(t *testing.T, what string, got, want float64) {
	t.Helper()
	if !(math.Abs(got-want) <= 1e-12*math.Abs(want)) {
		t.Errorf("%s = %.12g、正解は %.12g", what, got, want)
	}
}

func sinexLine(kind, id, station, obs1, obs2, end, unit string, value float64) string {
	return fmt.Sprintf(" %-4s %-4s %-3s %-9s %-4s %-4s 2026:217:00000 %s %-4s %21.4f %11.4f\n",
		kind, "G063", id, station, obs1, obs2, end, unit, value, 0.5)
}

func sinex() string {
	day, open := "2026:218:00000", "0000:000:00000"
	return "%=BIA 1.00\n" + sinexLine("OSB", "G09", "", "C1C", "", day, "ns", 9) + "+BIAS/SOLUTION\n*BIAS\n" +
		sinexLine("OSB", "G01", "", "C1C", "", day, "ns", 2) +
		sinexLine("OSB", "G01", "", "L1C", "", open, "m", 3) +
		sinexLine("DSB", "G01", "", "C1C", "C2W", day, "ns", 4) +
		sinexLine("OSB", "G", "TSKB", "C1C", "", day, "ns", 5) +
		sinexLine("OSB", "E03", "TSKB", "C1C", "", day, "ns", 6) +
		sinexLine("XXX", "G02", "", "C1C", "", day, "ns", 7) +
		"-BIAS/SOLUTION\n%=ENDBIA\n"
}

func TestReadSINEX(t *testing.T) {
	var b navstore.Biases
	n, err := ReadSINEX(strings.NewReader(sinex()), &b)
	if err != nil || n != 5 {
		t.Fatal(n, err)
	}
	g01, _ := gnss.ParseSat("G01")
	e03, _ := gnss.ParseSat("E03")
	c1c, at := gnss.ParseCode("1C"), gtime.Date(2026, 8, 5, 12, 0, 0)
	if len(b.Code[g01]) != 2 || len(b.Phase[g01]) != 1 {
		t.Fatalf("%+v %+v", b.Code[g01], b.Phase[g01])
	}
	near(t, "C1C", b.Code[g01][0].Value, 2e-9*coord.C)
	if r := b.Code[g01][1]; r.Kind != navstore.BiasDSB || r.Code[1] != gnss.ParseCode("2W") {
		t.Errorf("DSB %+v", r)
	}
	if r, ok := navstore.FindBias(b.Phase[g01], c1c, at.Add(1e8)); !ok || r.Value != 3 {
		t.Error("期限の無いバイアスが使えません")
	}
	if _, ok := navstore.FindBias(b.Code[g01], c1c, at.Add(86400)); ok {
		t.Error("期限の切れたバイアスを使っています")
	}
	st := b.Station["TSKB"]
	if st == nil || len(st.System[gnss.GPS]) != 1 || len(st.Sat[e03]) != 1 {
		t.Errorf("受信機のバイアス %+v", st)
	}
	if n, _ := ReadSINEX(strings.NewReader(""), &b); n != 0 || len(b.Code[g01]) != 0 || len(b.Station) != 0 {
		t.Error("前の値が残っています")
	}
}

func TestReadFCB(t *testing.T) {
	var b navstore.Biases
	s := "# header\n2026/08/05 00:00:00 2026/08/05 01:00:00.5 G01 0.5 0.1 0.25 0.1\n" +
		"2026/08/05 00:00:00 2026/08/05 01:00:00 R01 0.5 0.1 0.25 0.1\n" +
		"2026/08/05 00:00:00 2026/08/05 01:00:00 G02 0.5 0.1 0.25\n"
	if err := ReadFCB(strings.NewReader(s), &b); err != nil {
		t.Fatal(err)
	}
	g01, _ := gnss.ParseSat("G01")
	at := gtime.Date(2026, 8, 5, 1, 0, 0.4)
	r, ok := navstore.FindBias(b.FCB[g01], gnss.ParseCode("2W"), at)
	if !ok {
		t.Fatal("L2W がありません")
	}
	near(t, "L2W", r.Value, 0.25*coord.C/gnss.FreqL2)
	if _, ok := navstore.FindBias(b.FCB[g01], gnss.ParseCode("5Q"), at); ok {
		t.Error("書かれていない L5 があります")
	}
	if len(b.FCB[g01+1]) != 0 {
		t.Error("値の足りない行を使っています")
	}
}

func TestReadDCB(t *testing.T) {
	var b navstore.Biases
	s := "G01  1.0\nDIFFERENTIAL (P1-P2) CODE BIASES FOR SATELLITES\n\nG01                           2.000       0.010\n" +
		"DIFFERENTIAL (P1-C1) CODE BIASES\nG01                          -1.500       0.010\nG     ABCD                    3.000       0.010\n"
	if err := ReadDCB(strings.NewReader(s), &b); err != nil {
		t.Fatal(err)
	}
	g01, _ := gnss.ParseSat("G01")
	near(t, "P1-P2", b.DCB[g01].P1P2, 2e-9*coord.C)
	near(t, "P1-C1", b.DCB[g01].P1C1, -1.5e-9*coord.C)
	if b.DCB[g01].P2C2 != 0 {
		t.Error("P2-C2 は書かれていません")
	}
}

func FuzzReaders(f *testing.F) {
	f.Add(sinex())
	f.Add("2026/08/05 00:00:00 2026/08/05 01:00:00.5 G01 0.5 0.1 0.25 0.1\n")
	f.Fuzz(func(_ *testing.T, s string) {
		var b navstore.Biases
		_, _ = ReadSINEX(strings.NewReader(s), &b)
		_ = ReadFCB(strings.NewReader(s), &b)
		_ = ReadDCB(strings.NewReader(s), &b)
	})
}
