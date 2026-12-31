package solution

import (
	"bufio"
	"math"
	"os"
	"strconv"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

type optJSON struct {
	Posf, Times, Timef, Timeu, Degf, Outvel, Height, Geoid int
	Sep                                                    string
	MaxSolStd                                              golden.F
}

func (o *optJSON) output() config.Output {
	return config.Output{Format: config.SolFormat(o.Posf), TimeSys: config.TimeSys(o.Times), Calendar: o.Timef != 0,
		TimeDigits: o.Timeu, DMS: o.Degf != 0, Velocity: o.Outvel != 0, Geodetic: o.Height != 0,
		Geoid: coord.GeoidModel(o.Geoid), Sep: o.Sep, MaxStd: float64(o.MaxSolStd), Header: true}
}

type solJSON struct {
	Time       golden.Time
	RR, QR, QV golden.Fs
	Stat, NS   int
	Age, Ratio golden.F
	RB         golden.Fs
	Opt        optJSON
	Ssat       []struct {
		Sat         gnss.Sat
		VS          int
		Az, El, SNR golden.F
	}
}

func (j *solJSON) solution() *Solution {
	s := &Solution{Time: gtime.Time{Sec: j.Time.Time, Frac: float64(j.Time.Sec)}, Status: Status(j.Stat),
		NumSat: j.NS, Age: float32(j.Age), Ratio: float32(j.Ratio),
		Pos: j.RR.V3(), Vel: j.RR[3:].V3()}
	for i := range 6 {
		s.PosCov[i], s.VelCov[i] = float32(j.QR[i]), float32(j.QV[i])
	}
	return s
}

func (j *solJSON) sats() (s []SatStatus) {
	for _, x := range j.Ssat {
		s = append(s, SatStatus{Sat: x.Sat, Used: x.VS != 0, AzEl: coord.AzEl{Az: float64(x.Az), El: float64(x.El)},
			Signals: []SignalStatus{{SNR: uint16(math.Round(float64(x.SNR) * 1000))}}})
	}
	return s
}

type outS struct{ S string }

func diff(t *testing.T, got []byte, want string) {
	t.Helper()
	if string(got) != want {
		t.Errorf("\n結果 %q\n正解 %q", got, want)
	}
}

// TestSolutionGolden は、全書式の出力が MALIB と同じ文字列になることを確かめる。
// NMEA の方位は前の行から引き継ぐので、MALIB の実行と同じ順に処理する。
func TestSolutionGolden(t *testing.T) {
	dir := 0.0
	golden.Each(t, "outsols", func(t *testing.T, in solJSON, out outS) {
		w := NewWriter(in.Opt.output(), nil)
		w.dir = dir
		diff(t, w.AppendSolution(nil, in.solution(), in.RB.V3()), out.S)
		dir = w.dir
	})
	golden.Each(t, "outnmea_rmc", func(t *testing.T, in solJSON, out outS) {
		w := NewWriter(config.Output{}, nil)
		w.dir = dir
		diff(t, w.appendRMC(nil, in.solution()), out.S)
		dir = w.dir
	})
	golden.Each(t, "outnmea_gga", func(t *testing.T, in solJSON, out outS) {
		diff(t, NewWriter(config.Output{}, nil).appendGGA(nil, in.solution()), out.S)
	})
	golden.Each(t, "outnmea_gsa", func(t *testing.T, in solJSON, out outS) {
		diff(t, appendGSA(nil, in.solution(), in.sats()), out.S)
	})
	golden.Each(t, "outnmea_gsv", func(t *testing.T, in solJSON, out outS) {
		diff(t, appendGSV(nil, in.sats()), out.S)
	})
}

func TestHeaderGolden(t *testing.T) {
	golden.Each(t, "outsolheads", func(t *testing.T, in struct{ Opt optJSON }, out outS) {
		diff(t, NewWriter(in.Opt.output(), nil).AppendHeader(nil), out.S)
	})
}

func TestSuppress(t *testing.T) {
	s := &Solution{Time: gtime.FromGPS(2430, 30), Status: PPP, Pos: coord.ECEF{-3957240, 3310370, 3737529}, PosCov: Cov{4, 1, 1}}
	o := config.Default().Output
	put := func() int { return len(NewWriter(o, nil).AppendSolution(nil, s, coord.ECEF{})) }
	if put() == 0 {
		t.Error("出力がありません")
	}
	o.MaxStd = 1.9
	if put() != 0 {
		t.Error("誤差の大きい解を書いています")
	}
	o.MaxStd = 0
	o.Format = config.FormatENU
	if put() != 0 {
		t.Error("基準局のない基線を書いています")
	}
	o.Format = config.FormatNMEA
	for _, c := range []struct {
		iv float64
		ok bool
	}{{0, true}, {-1, false}, {30, true}, {20, false}} {
		o.NMEAInterval = [2]float64{c.iv, c.iv}
		sats := []SatStatus{{Sat: 1, Used: true, AzEl: coord.AzEl{El: 1}}}
		n := len(NewWriter(o, nil).AppendSatellites(nil, s, sats))
		if (put() != 0) != c.ok || (n != 0) != c.ok {
			t.Errorf("間隔 %v: %d %d", c.iv, put(), n)
		}
	}
	s.Status = None
	o.NMEAInterval = [2]float64{}
	if put() != 0 {
		t.Error("解なしを書いています")
	}
}

func TestSpecialNumbers(t *testing.T) {
	l := line{}
	l.f(math.NaN(), 6, 2).f(math.Inf(-1), 6, 2).z(-1.5, 6, 2).z(math.NaN(), 5, 1).zd(-3, 4).d(-3, 4)
	if g := string(l.b); g != "   nan  -inf-01.50  nan-003  -3" {
		t.Errorf("%q", g)
	}
}

// TestStatFile は、環境変数 MALIB_STAT の統計ファイルを読み、同じ値から作った記録が
// 元の行と一致することを確かめる。書式と欄の順の確認が目的。
func TestStatFile(t *testing.T) {
	path := os.Getenv("MALIB_STAT")
	if path == "" {
		t.Skip("MALIB_STAT に MALIB の統計ファイルを指定してください")
	}
	f, err := os.Open(path)
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	var want strings.Builder
	var st *Stat
	var sats []SatStatus
	var tm gtime.Time
	epochs := 0
	flush := func() {
		if st == nil {
			return
		}
		epochs++
		b := AppendResiduals(AppendStat(nil, st), tm, sats, 10)
		if string(b) != want.String() {
			t.Fatalf("%d エポック目\n結果\n%s\n正解\n%s", epochs, b, want.String())
		}
		want.Reset()
	}
	sc := bufio.NewScanner(f)
	for sc.Scan() {
		a := strings.Split(sc.Text(), ",")
		n := func(i int) float64 {
			v, err := strconv.ParseFloat(a[i], 64)
			if err != nil {
				t.Fatal(err)
			}
			return v
		}
		azel := func(i int) coord.AzEl { return coord.AzEl{Az: n(i) * coord.Deg, El: n(i+1) * coord.Deg} }
		sat := func(i int) gnss.Sat { s, _ := gnss.ParseSat(a[i]); return s }
		if a[0] == "$POS" {
			flush()
			tm = gtime.FromGPS(int(n(1)), n(2))
			st, sats = &Stat{Time: tm, Status: Status(n(3))}, nil
			for i := range 3 {
				st.Pos[i] = Estimate{n(4 + i), n(7 + i)}
			}
		}
		want.WriteString(sc.Text() + "\n")
		switch a[0] {
		case "$POS":
		case "$VELACC":
			st.Motion = &Motion{coord.ENU{n(4), n(5), n(6)}, coord.ENU{n(7), n(8), n(9)}}
			st.MotionFixed = Motion{coord.ENU{n(10), n(11), n(12)}, coord.ENU{n(13), n(14), n(15)}}
		case "$CLK":
			st.Clock = [4]float64{n(5), n(6), n(7), n(8)}
		case "$ISB":
			st.PPP = new(PPPStat)
			for i := range 8 {
				st.PPP.ISB[i] = Estimate{n(4 + i), n(12 + i)}
			}
		case "$TROP":
			st.Trop = append(st.Trop, Estimate{n(5), n(6)})
		case "$TRPG":
			st.PPP.Gradient = &[2]Estimate{{n(5), n(7)}, {n(6), n(8)}}
		case "$DOP":
			st.PPP.NumDOP, st.PPP.DOP = int(n(4)), coord.DOP{G: n(5), P: n(6), H: n(7), V: n(8)}
		case "$SUB":
			st.PPP.SSR, st.PPP.Substitute = n(4) != 0, int(n(5))
		case "$ION":
			st.Iono = append(st.Iono, IonoStat{sat(4), azel(5), Estimate{n(7), n(8)}})
		case "$SAT":
			if n(4) == 1 {
				sats = append(sats, SatStatus{Sat: sat(3), Used: true, AzEl: azel(5)})
			}
			p := &sats[len(sats)-1]
			p.Signals = append(p.Signals, SignalStatus{n(7), n(8), n(9) != 0, uint16(math.Round(n(10) * 1000)),
				uint8(n(11)), gnss.LLI(n(12)), int(n(13)), int(n(14)), int(n(15)), int(n(16))})
		default:
			t.Fatalf("知らない記録 %s", a[0])
		}
	}
	flush()
	if epochs == 0 {
		t.Fatal("記録がありません")
	}
	t.Log(epochs, "エポック")
}

// TestOptionHeader は、MALIB の rnx2rtkp が書いた見出しと比べる。
func TestOptionHeader(t *testing.T) {
	for _, x := range []string{"a", "b", "c"} {
		c, warns, err := config.Load("testdata/header_"+x+".conf", config.Rnx2rtkp)
		if err != nil || warns != nil {
			t.Fatal(warns, err)
		}
		want, err := os.ReadFile("testdata/header_" + x + ".txt")
		if err != nil {
			t.Fatal(err)
		}
		w := NewWriter(c.Output, nil)
		b := AppendOptions(nil, c)
		if c.Mode.Relative() && c.Mode != config.MovingBase {
			r, _ := c.Antenna[1].Fixed()
			b = append(w.AppendBase(append(b, "% ref pos    :"...), r), '\n')
		}
		diff(t, w.AppendHeader(append(b, "%\n"...)), string(want))
	}
}
