package engine

import (
	"errors"
	"math"
	"slices"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/rtk"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

func TestSelectSignals(t *testing.T) {
	c := &config.Signals{GPSIIF: config.GPSL1CAL2PL5, Galileo: 2, QZS3: 1, BeiDou2: config.BDSB1IB2, BeiDou3: config.BDSB1CB2a}
	for _, x := range []struct{ sat, block, in, want string }{
		{"G01", "BLOCK IIF", "1C 2L 2W 5Q", "1C 2W 5Q -"},
		{"G01", "BLOCK IIF           ", "1C 2W", "1C 2W - -"},
		{"G01", "", "1C 2W 5Q", "1C 2W - -"},
		{"R01", "GLONASS-M", "1P 2C 1C", "1P 2C - -"},
		{"E01", "GALILEO-2", "1C 5Q 7Q 6C", "1C 5Q 7Q -"},
		{"E01", "", "1C 5Q 7Q 6C", "1C 5Q - -"},
		{"J03", "QZSS-3G", "1C 1L 2L 5Q", "1C 2L - -"},
		{"J02", "", "1C 1L 2L 5Q", "1L 5Q - -"},
		{"C06", "BEIDOU-2I", "2I 6I 7I", "2I 7I - -"},
		{"C20", "BEIDOU-3M-CAST", "2I 1P 5P 6I", "1P 5P - -"},
		{"C20", "", "2I 1P 5P 6I", "2I 6I - -"},
		{"I03", "", "5A", "- - - -"},
	} {
		s, err := gnss.ParseSat(x.sat)
		if err != nil {
			t.Fatal(err)
		}
		o := gnss.Observation{Sat: s}
		for i, n := range strings.Fields(x.in) {
			o.Signal[i] = gnss.Signal{Code: gnss.ParseCode(n), Range: 1}
		}
		selectSignals(&o, picks(s.SystemOf(x.block), x.block, c))
		var got []string
		for i := range maxPicks {
			n := "-"
			if o.Signal[i].Range != 0 {
				n = o.Signal[i].Code.String()
			}
			got = append(got, n)
		}
		if g := strings.Join(got, " "); g != x.want {
			t.Errorf("%s %q: %s を %s に置き換えました。正しくは %s", x.sat, x.block, x.in, g, x.want)
		}
	}
}

func TestSession(t *testing.T) {
	c := config.Default()
	c.Mode, c.Systems, c.Iono, c.Trop = config.Single, gnss.GPS|gnss.Galileo, config.IonoBroadcast, config.TropSaastamoinen
	b := enginetest.Constellation()
	nav := navstore.New()
	nav.PutBroadcast(b)
	s, err := NewSession(c, new(Reference))
	if err != nil {
		t.Fatal(err)
	}
	pos := coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}.ECEF()
	when := enginetest.T0.Add(600)
	obs := enginetest.Observe(b, pos, [3]float64{}, when, 1000, 12)
	input := append([]gnss.Observation(nil), obs...)

	r := s.Process(Epoch{Rover: obs}, nav)
	if r.Reason != nil || r.Solution.Status != solution.Single || r.Solution.Pos.Sub(pos).Norm() > 1e-3 {
		t.Fatalf("%v、位置 %v", r.Reason, r.Solution.Pos)
	}
	if r.Stat == nil || math.Abs(r.Stat.Clock[0]-1000/coord.C*1e9) > 0.01 || r.Stat.Pos[0].X != r.Solution.Pos[0] {
		t.Errorf("統計 %+v", r.Stat)
	}
	if len(r.Sats) != len(obs) || r.Sats[0].Sat != obs[0].Sat || r.Sats[0].Signals[0].SNR != 45000 {
		t.Errorf("衛星 %+v", r.Sats)
	}
	for i := range obs {
		if obs[i] != input[i] {
			t.Fatal("入力の観測を書き換えています")
		}
	}

	// 写しは、次のエポックで変わらない。
	kept := r.Clone()
	snr, clock := kept.Sats[0].Signals[0].SNR, kept.Stat.Clock[0]
	next := enginetest.Observe(b, pos, [3]float64{}, when.Add(30), 5000, 12)
	next[0].Signal[0].SNR = 30000
	if r = s.Process(Epoch{Rover: next}, nav); r.Reason != nil {
		t.Fatal(r.Reason)
	}
	if kept.Sats[0].Signals[0].SNR != snr || kept.Stat.Clock[0] != clock || r.Stat.Clock[0] == clock {
		t.Error("写しが変わっています")
	}
	if r = s.Process(Epoch{Rover: obs[:3]}, nav); r.Reason == nil || r.Stat != nil || r.Solution.Status != solution.None {
		t.Errorf("衛星不足: %v、%v", r.Reason, r.Solution.Status)
	}

	// 基準局との相対測位。基準局の観測が無ければ、単独測位の解を出すかどうかを設定で選ぶ。
	c.Mode, c.NumFreq = config.DGPS, 1
	ref := new(Reference)
	ref.Base.Pos = pos
	if s, err = NewSession(c, ref); err != nil {
		t.Fatal(err)
	}
	base := slices.Clone(obs)
	if r = s.Process(Epoch{Rover: obs, Base: base}, nav); r.Reason != nil || r.Solution.Status != solution.DGPS || r.Base != pos || r.Stat == nil {
		t.Errorf("基準局の観測があるときは DGPS の解(Q=%d)と統計が出るはずです: Q=%d、解けない理由 %v、基準局の位置 %v(正しくは %v)、統計 %v",
			solution.DGPS, r.Solution.Status, r.Reason, r.Base, pos, r.Stat)
	}
	if r = s.Process(Epoch{Rover: obs}, nav); !errors.Is(r.Reason, rtk.ErrNoBase) || r.Solution.Status != solution.None || r.Stat != nil {
		t.Errorf("基準局の観測が無いときは、解を出さず(Q=%d)、理由が「%v」になるはずです: Q=%d、理由「%v」、統計 %v",
			solution.None, rtk.ErrNoBase, r.Solution.Status, r.Reason, r.Stat)
	}
	c.Output.Single = true
	if r = s.Process(Epoch{Rover: obs}, nav); r.Reason != nil || r.Solution.Status != solution.Single {
		t.Errorf("out-outsingle=on で基準局の観測が無いときは、単独測位の解(Q=%d)が出るはずです: Q=%d、解けない理由 %v",
			solution.Single, r.Solution.Status, r.Reason)
	}

	c.Iono, c.NumFreq = config.IonoFree, 1
	if _, err := NewSession(c, ref); err == nil || !strings.Contains(err.Error(), "pos1-frequency") {
		t.Errorf("電離層フリー結合(pos1-ionoopt=dual-freq)には2周波が要るので、1周波(pos1-frequency=l1)では、"+
			"NewSession が pos1-frequency を直すよう求める誤りを返すはずです: 返った誤り %v", err)
	}
}

func TestCheckSession(t *testing.T) {
	for name, x := range map[string]struct {
		set func(*config.Config)
		ok  bool
	}{
		"static":     {func(*config.Config) {}, true},
		"ppp-static": {func(c *config.Config) { c.Mode, c.Trop = config.PPPStatic, config.TropZTD }, true},
		"保持":         {func(c *config.Config) { c.AR.Mode = config.ARFixHold }, true},
		"使わない":       {func(c *config.Config) { c.AR.Session, c.Mode = false, config.Kinematic }, true},
		"キネマティック":    {func(c *config.Config) { c.Mode = config.Kinematic }, false},
		"電離層を推定":     {func(c *config.Config) { c.Iono = config.IonoEstimate }, false},
		"整数を決めない":    {func(c *config.Config) { c.AR.Mode = config.AROff }, false},
		"瞬時":         {func(c *config.Config) { c.AR.Mode = config.ARInstantaneous }, false},
		"前後の結合":      {func(c *config.Config) { c.Direction = config.Combined }, false},
	} {
		c := config.Default()
		c.Mode, c.Iono, c.NumFreq, c.AR.Mode, c.AR.Session = config.Static, config.IonoFree, 2, config.ARContinuous, true
		x.set(c)
		if _, err := NewSession(c, new(Reference)); (err == nil) != x.ok {
			t.Errorf("%s: %v", name, err)
		}
	}
}
