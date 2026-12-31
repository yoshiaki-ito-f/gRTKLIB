package gnss

import (
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
)

func TestSatGolden(t *testing.T) {
	golden.Each(t, "satno", func(t *testing.T, in struct{ Sys, PRN int }, out struct{ Sat Sat }) {
		if s := NewSat(System(in.Sys), in.PRN); s != out.Sat && in.Sys != int(BeiDou2) {
			t.Errorf("%v: %d、正解は %d", in, s, out.Sat)
		}
	})
	golden.Each(t, "satsys", func(t *testing.T, in struct{ Sat int }, out struct{ Sys, PRN int }) {
		if in.Sat < 0 || in.Sat > 255 {
			return
		}
		if s := Sat(in.Sat); int(s.System()) != out.Sys || s.PRN() != out.PRN {
			t.Errorf("%v: %v %d、正解は %v", in, s.System(), s.PRN(), out)
		}
	})
	golden.Each(t, "satsys_bd2", func(t *testing.T, in struct {
		Sat  int
		Type string
	}, out struct{ Sys, PRN int }) {
		if s := Sat(in.Sat); in.Sat >= 0 && int(s.SystemOf(in.Type)) != out.Sys {
			t.Errorf("%v: %v、正解は %v", in, s.SystemOf(in.Type), out)
		}
	})
	golden.Each(t, "satno2id", func(t *testing.T, in struct{ Sat int }, out struct{ ID string }) {
		if in.Sat >= 0 && Sat(in.Sat).String() != out.ID {
			t.Errorf("%v: %v、正解は %v", in, Sat(in.Sat), out)
		}
	})
	golden.Each(t, "satid2no", func(t *testing.T, in struct{ ID string }, out struct{ Sat Sat }) {
		if in.ID == "120abc" {
			return // 数字の後の余分な文字は、MALIB は無視するが Go版は誤りとする
		}
		if s, err := ParseSat(in.ID); s != out.Sat || (err != nil) != (s == 0) {
			t.Errorf("%q: %d %v、正解は %d", in.ID, s, err, out.Sat)
		}
	})
}

func TestSatRoundTrip(t *testing.T) {
	for s := Sat(1); s <= MaxSat; s++ {
		if !s.Valid() || NewSat(s.System(), s.PRN()) != s {
			t.Errorf("%d: %v %d", s, s.System(), s.PRN())
		}
		if g, err := ParseSat(s.String()); g != s || err != nil {
			t.Errorf("%v: %d %v", s, g, err)
		}
	}
	for _, s := range []string{"", "G", "G00", "G-1", "G1x", "あ1", "120abc", "R28"} {
		if g, err := ParseSat(s); err == nil {
			t.Errorf("%q を %v と読んでいます", s, g)
		}
	}
	if g, _ := ParseSat(" G 5"); g != 5 {
		t.Error("空白入りの衛星名")
	}
}

type sysCode struct {
	Sys  int
	Code Code
}

func TestSignalGolden(t *testing.T) {
	golden.Each(t, "code2obs", func(t *testing.T, in struct{ Code int }, out struct{ Obs string }) {
		if in.Code >= 0 && in.Code < 256 && Code(in.Code).String() != out.Obs {
			t.Errorf("%v: %v、正解は %v", in, Code(in.Code), out)
		}
	})
	golden.Each(t, "obs2code", func(t *testing.T, in struct{ Obs string }, out struct{ Code Code }) {
		if c := ParseCode(in.Obs); c != out.Code {
			t.Errorf("%v: %d、正解は %v", in, c, out)
		}
	})
	golden.Each(t, "code2idx", func(t *testing.T, in sysCode, out struct{ Idx int }) {
		want := out.Idx
		if in.Code.Band() == 0 || bandsOf(System(in.Sys)) == nil {
			want = -1 // MALIB は 0(第1周波数)を返す。Go版は無効とする
		}
		if i := BandIndex(System(in.Sys), in.Code.Band()); i != want {
			t.Errorf("%v: %d、正解は %d", in, i, want)
		}
	})
	golden.Each(t, "code2freq", func(t *testing.T, in struct {
		sysCode
		FCN int
	}, out struct{ Freq golden.F }) {
		if f := Frequency(System(in.Sys), in.Code, in.FCN); f != float64(out.Freq) {
			t.Errorf("%v: %v、正解は %v", in, f, out)
		}
	})
	golden.Each(t, "freq_idx2freq_num", func(t *testing.T, in struct {
		Sys int
		Idx int `json:"freq_idx"`
	}, out struct {
		Num int `json:"freq_num"`
	}) {
		if n := BandNumber(System(in.Sys), in.Idx); n != out.Num {
			t.Errorf("%v: %v、正解は %v", in, n, out)
		}
	})
	golden.Each(t, "getcodepri", func(t *testing.T, in struct {
		sysCode
		Opt string
	}, out struct{ Pri int }) {
		if p := CodePriority(System(in.Sys), in.Code, in.Opt); p != out.Pri {
			t.Errorf("%v: %v、正解は %v", in, p, out)
		}
	})
}

func TestWeightIndex(t *testing.T) {
	for _, c := range []struct {
		sys  System
		sig  string
		want int
	}{
		{GPS, "1C", 0}, {GPS, "2W", 1}, {GPS, "2L", 2}, {GPS, "5Q", 3}, {GPS, "1L", -1},
		{QZSS, "1L", 0}, {QZSS, "1C", 2}, {QZSS, "1E", 3}, {QZSS, "2S", 4}, {QZSS, "6L", -1},
		{BeiDou, "5P", 2}, {BeiDou2, "7I", 3}, {NavIC, "5A", -1}, {GPS, "", -1},
	} {
		if g := WeightIndex(c.sys, ParseCode(c.sig)); g != c.want {
			t.Errorf("%v %s: %d、正解は %d", c.sys, c.sig, g, c.want)
		}
	}
	for sys, w := range weightSignals {
		for i := range w {
			if g := WeightIndex(sys, WeightSignal(sys, i)); g != i {
				t.Errorf("%v %d: %d", sys, i, g)
			}
		}
	}
}

func TestSelectionGolden(t *testing.T) {
	golden.Each(t, "satexclude", func(t *testing.T, in struct {
		Sat    Sat
		Var    golden.F
		SVH    int
		Exsats Override
		Navsys System
		Opt    int
	}, out struct{ Excluded int }) {
		var sel *Selection
		if in.Opt != 0 {
			sel = &Selection{Systems: in.Navsys}
			sel.Override[in.Sat] = in.Exsats
		}
		if g := sel.Excluded(in.Sat, float64(in.Var), in.SVH); g != (out.Excluded != 0) {
			t.Errorf("%+v: %v", in, g)
		}
	})
}

func TestMaskGolden(t *testing.T) {
	golden.Each(t, "testsnr", func(t *testing.T, in struct {
		Base, Idx    int
		El, SNR      golden.F
		Ena          [2]int
		Mask0, Mask1 golden.Fs
	}, out struct{ Masked int }) {
		if in.Ena[in.Base] == 0 || in.Idx < 0 || in.Idx >= NumFreq {
			return // 使うかどうかの判定は呼び出し側の役目
		}
		var m SNRMask
		switch in.Idx {
		case 0:
			m = SNRMask(in.Mask0.Slice())
		case 1:
			m = SNRMask(in.Mask1.Slice())
		}
		if g := m.Masked(float64(in.El), float64(in.SNR)); g != (out.Masked != 0) {
			t.Errorf("%+v: %v", in, g)
		}
	})
	var m ElevationMask
	for i := range m {
		m[i] = int16(i * 37 % 300)
	}
	golden.Each(t, "testelmask", func(t *testing.T, in struct{ Azel golden.Fs }, out struct{ Masked int }) {
		if g := m.Masked(coord.AzEl{Az: float64(in.Azel[0]), El: float64(in.Azel[1])}); g != (out.Masked != 0) {
			t.Errorf("%+v: %v", in, g)
		}
	})
	m[0] = 100
	if !m.Masked(coord.AzEl{Az: -1e-18, El: 5 * coord.Deg}) {
		t.Error("方位角がわずかに負のとき、0 度のマスクを使う")
	}
}

func TestSNRWeight(t *testing.T) {
	w := SNRWeight{Margin: 10, Ratio: 0.5}
	for i := range w.Threshold[0] {
		w.Threshold[0][i] = 30 + float64(i)
	}
	c := ParseCode("1C")
	for _, x := range []struct{ el, snr, want float64 }{
		{12.5, 31.5, 1}, {12.5, 29.5, 4}, {12.5, 21.4, 0}, {0, 30, 1}, {0, 28, 4}, {90, 46, 1}, {90, 44, 4},
	} {
		if g := w.Factor(GPS, c, x.el*coord.Deg, x.snr); g < x.want-1e-9 || g > x.want+1e-9 {
			t.Errorf("%v: %v", x, g)
		}
	}
	if g := (&SNRWeight{}).Factor(GPS, c, 1, 0); g != 1 {
		t.Error("設定なしで重みが変わっています")
	}
}
