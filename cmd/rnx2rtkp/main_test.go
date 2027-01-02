package main

import (
	"math"
	"os"
	"path/filepath"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/postproc"
)

func TestParse(t *testing.T) {
	conf := filepath.Join(t.TempDir(), "a.conf")
	if err := os.WriteFile(conf, []byte("pos1-posmode=single\npos1-elmask=20\npos1-navsys=8\n"), 0o600); err != nil {
		t.Fatal(err)
	}
	var stderr strings.Builder
	job := &postproc.Job{Stderr: &stderr}
	// 設定ファイルが後ろにあっても、ほかのオプションを優先する。
	args := "a.obs -m 12.5 -sys G,E,J -ts 2026/8/5 1:02:03.5 -te 2026/08/06 00:00:00 -ti 30 -o out.pos -y 2 -t -d 5 -s , " +
		"-l 38 140 150 -v 2.5 -f 3 -ign_chierr -subssr b.l6 -sta MIZU -opkf 2 -k " + conf + " a.nav"
	if done, err := parse(job, strings.Fields(args)); done || err != nil || stderr.String() != "" {
		t.Fatal(done, err, stderr.String())
	}
	c := job.Config
	if c.Mode != config.Single || math.Abs(c.ElMask-12.5*coord.Deg) > 1e-15 || c.Systems != gnss.GPS|gnss.Galileo|gnss.QZSS {
		t.Errorf("モード %v、仰角 %v、衛星系 %v", c.Mode, c.ElMask, c.Systems)
	}
	if c.Interval != 30 || c.NumFreq != 3 || c.AR.Ratio != 2.5 || !c.NoChiTest || c.Antenna[0].Pos != [3]float64{38, 140, 150} || c.Antenna[1].PosType != config.PosLLH {
		t.Errorf("設定 %+v", c)
	}
	if o := c.Output; !o.Calendar || o.TimeDigits != 5 || o.Sep != "," || o.Stat != config.StatResidual {
		t.Errorf("出力 %+v", o)
	}
	if job.Start != gtime.Date(2026, 8, 5, 1, 2, 3.5) || job.End != gtime.Date(2026, 8, 6, 0, 0, 0) || job.Output != "out.pos" || job.SubstituteSSR != "b.l6" || job.Station != "MIZU" || job.FilterLevel != 2 {
		t.Errorf("%+v", job)
	}
	if strings.Join(job.Inputs, " ") != "a.obs a.nav" {
		t.Errorf("入力 %v", job.Inputs)
	}
}

func TestRunMessages(t *testing.T) {
	for args, want := range map[string]string{
		"-?":                 "usage: rnx2rtkp",
		"-ver":               version,
		"-q a.obs":           "error: -q: invalid argument",
		"-m x a.obs":         `error: -m: invalid value "x"`,
		"-p 9 a.obs":         `error: -p: invalid value "9"`,
		"-sys G,X a.obs":     `error: -sys: invalid value "G,X"`,
		"-ts 2026/08/05":     "error: -ts: missing value",
		"-ts a b a.obs":      `error: -ts: invalid value "a b"`,
		"-p 0 -opkf 1 a.obs": "error: -opkf can be used only in PPP modes",
		"-opkf 4 a.obs":      "error: -opkf",
		"-sbfatt a a.obs":    "error: -sbfatt",
		"-k /no/file a.obs":  "error: ",
		"":                   "error: no input files",
		"-p 2 no.obs no.nav": "error: rover observation file not found: no.obs",
		"-p 0 no.obs no.nav": "error: broadcast ephemeris file not found: no.nav",
	} {
		var stdout, stderr strings.Builder
		code := run(strings.Fields(args), &stdout, &stderr)
		if ok := args == "-?" || args == "-ver"; (code == 0) != ok || code != 0 && code != 1 {
			t.Errorf("%q: 終了コード %d", args, code)
		}
		if !strings.Contains(stderr.String(), want) || stdout.String() != "" {
			t.Errorf("%q: %s", args, stderr.String())
		}
	}
}
