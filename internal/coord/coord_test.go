package coord

import (
	"bytes"
	"encoding/binary"
	"math"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

type fs = golden.Fs

func geo(p fs) Geodetic { return Geodetic{Lat: float64(p[0]), Lon: float64(p[1]), H: float64(p[2])} }

func m3(p fs) Mat3 { return Mat3(p.Slice()) }

func TestPositionGolden(t *testing.T) {
	golden.Each(t, "ecef2pos", func(t *testing.T, in struct{ R fs }, out struct{ Pos fs }) {
		g := ECEF(in.R.V3()).Geodetic()
		golden.Near(t, "pos", []float64{g.Lat, g.Lon}, out.Pos.Slice()[:2], 1e-15, 1e-15)
		golden.Near(t, "h", []float64{g.H}, out.Pos.Slice()[2:], 1e-15, 5e-9)
	})
	golden.Each(t, "pos2ecef", func(t *testing.T, in struct{ Pos fs }, out struct{ R fs }) {
		r := geo(in.Pos).ECEF()
		golden.Near(t, "r", r[:], out.R.Slice(), 0, 5e-9)
	})
}

func TestENUGolden(t *testing.T) {
	golden.Each(t, "ecef2enu", func(t *testing.T, in struct{ Pos, R fs }, out struct{ E fs }) {
		e := geo(in.Pos).ToENU(ECEF(in.R.V3()))
		golden.Near(t, "e", e[:], out.E.Slice(), 1e-15, 1e-10)
	})
	golden.Each(t, "enu2ecef", func(t *testing.T, in struct{ Pos, E fs }, out struct{ R fs }) {
		r := geo(in.Pos).ToECEF(ENU(in.E.V3()))
		golden.Near(t, "r", r[:], out.R.Slice(), 1e-15, 1e-10)
	})
	golden.Each(t, "xyz2enu", func(t *testing.T, in struct{ Pos fs }, out struct{ E fs }) {
		e := geo(in.Pos).Rotation()
		golden.Near(t, "E", e[:], out.E.Slice(), 0, 1e-15)
	})
	golden.Each(t, "covenu", func(t *testing.T, in struct{ Pos, P fs }, out struct{ Q fs }) {
		q := geo(in.Pos).CovToENU(m3(in.P))
		golden.Near(t, "Q", q[:], out.Q.Slice(), 0, 1e-14)
	})
	golden.Each(t, "covecef", func(t *testing.T, in struct{ Pos, Q fs }, out struct{ P fs }) {
		p := geo(in.Pos).CovToECEF(m3(in.Q))
		golden.Near(t, "P", p[:], out.P.Slice(), 0, 1e-14)
	})
}

func TestRangeGolden(t *testing.T) {
	golden.Each(t, "geodist", func(t *testing.T, in struct{ RS, RR fs }, out struct {
		R golden.F
		E fs
	}) {
		r, e, ok := Range(ECEF(in.RS.V3()), ECEF(in.RR.V3()))
		if ok != (out.R >= 0) {
			t.Fatalf("ok=%v、正解は %v", ok, out.R)
		}
		if ok {
			golden.Same(t, "r", []float64{r}, []float64{float64(out.R)})
			golden.Same(t, "e", e[:], out.E.Slice())
		}
	})
	golden.Each(t, "satazel", func(t *testing.T, in struct{ Pos, E fs }, out struct{ Azel fs }) {
		a := geo(in.Pos).AzEl(ECEF(in.E.V3()))
		golden.Near(t, "azel", []float64{a.Az, a.El}, out.Azel.Slice(), 1e-13, 1e-13)
	})
}

func TestDOPGolden(t *testing.T) {
	golden.Each(t, "dops", func(t *testing.T, in struct {
		NS    int
		Azel  fs
		Elmin golden.F
	}, out struct{ DOP fs }) {
		var s []AzEl
		for i := range in.NS {
			s = append(s, AzEl{float64(in.Azel[2*i]), float64(in.Azel[2*i+1])})
		}
		d := ComputeDOP(s, float64(in.Elmin))
		golden.Near(t, "dop", []float64{d.G, d.P, d.H, d.V}, out.DOP.Slice(), 1e-9, 0)
	})
}

func TestDMSGolden(t *testing.T) {
	golden.Each(t, "deg2dms", func(t *testing.T, in struct {
		Deg  golden.F
		NDec int
	}, out struct{ DMS fs }) {
		d := ToDMS(float64(in.Deg), in.NDec)
		golden.Same(t, "dms", []float64{d.Deg, d.Min, d.Sec}, out.DMS.Slice())
	})
	golden.Each(t, "dms2deg", func(t *testing.T, in struct{ DMS fs }, out struct{ Deg golden.F }) {
		v := in.DMS.V3()
		golden.Same(t, "deg", []float64{DMS{v[0], v[1], v[2]}.Degrees()}, []float64{float64(out.Deg)})
	})
}

func TestECIToECEFGolden(t *testing.T) {
	golden.Each(t, "eci2ecef", func(t *testing.T, in struct {
		Tutc golden.Time
		Erpv fs
	}, out struct {
		U    fs
		GMST golden.F
	}) {
		if in.Tutc.Time == 0 {
			// 直前の結果を使い回す処理が時刻 0 で誤って働き、MALIB は 0 を返す。
			// Go版は使い回しをしないので比べない。
			return
		}
		u, gmst := ECIToECEF(gtime.Time{Sec: in.Tutc.Time, Frac: float64(in.Tutc.Sec)},
			ERP{XP: float64(in.Erpv[0]), YP: float64(in.Erpv[1]), UT1UTC: float64(in.Erpv[2]), LOD: float64(in.Erpv[3])})
		golden.Near(t, "gmst", []float64{gmst}, []float64{float64(out.GMST)}, 0, 1e-12)
		golden.Near(t, "U", u[:], out.U.Slice(), 0, 2e-12)
	})
}

func TestGeoidGolden(t *testing.T) {
	golden.Each(t, "geoidh", func(t *testing.T, in struct{ Pos fs }, out struct{ H golden.F }) {
		h, ok := EmbeddedGeoid.Height(geo(in.Pos))
		if !ok && out.H != 0 {
			t.Fatal("範囲外と判定しています")
		}
		golden.Near(t, "h", []float64{h}, []float64{float64(out.H)}, 0, 1e-9)
	})
}

// TestGeoidFiles は、外部モデルの読み取り位置を、位置から決まる値を並べた
// 小さなファイルの代わりの読み取り器で確かめる。
func TestGeoidFiles(t *testing.T) {
	deg := func(lat, lon float64) Geodetic { return Geodetic{Lat: lat * Deg, Lon: lon * Deg} }
	b := make([]byte, 1440*721*2)
	for j := range 721 {
		for i := range 1440 {
			binary.BigEndian.PutUint16(b[2*(i+j*1440):], uint16(int16(i-5*j)))
		}
	}
	g, err := newGeoid(GeoidEGM96, bytes.NewReader(b))
	if err != nil {
		t.Fatal(err)
	}
	// 緯度 35.1 度は上から 219.6 行目、東経 139.6 度は 558.4 列目。
	h, ok := g.Height(deg(35.1, 139.6))
	if want := (558.4 - 5*219.6) * 0.01; !ok || math.Abs(h-want) > 1e-9 {
		t.Errorf("EGM96: %v %v、正解は %v", h, ok, want)
	}
	// 経度 359.9 度は最後の列と先頭の列の間。
	if h, ok = g.Height(deg(90, -0.1)); !ok || math.Abs(h-(1439*0.4)*0.01) > 1e-9 {
		t.Errorf("EGM96 の折り返し: %v %v", h, ok)
	}
	if _, ok = g.Height(deg(math.NaN(), 0)); ok {
		t.Error("NaN の位置で値を返しています")
	}
	short, _ := newGeoid(GeoidEGM96, bytes.NewReader(b[:100]))
	if _, ok := short.Height(deg(0, 0)); ok {
		t.Error("短いファイルで値を返しています")
	}
	if _, _, err := OpenGeoid(GeoidEGM96, t.TempDir()+"/none"); err == nil {
		t.Error("無いファイルを開けています")
	}
}
