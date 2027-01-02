package rtserver

import (
	"math"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
)

// TestGolden は、受信の記録を処理した結果を、同じ順に処理した MALIB の rtkrcv の結果と全エポック比べる。
// 正解データは tools/golden で作る。
func TestGolden(t *testing.T) {
	golden, data := os.Getenv("MALIB_GOLDEN_RT"), os.Getenv("MALIB_DATA")
	if golden == "" || data == "" {
		t.Skip("正解データか検証データがありません(MALIB_GOLDEN_RT と MALIB_DATA で場所を指定できます)")
	}
	rows := func(path string) (out [][]string) {
		b, err := os.ReadFile(path)
		if err != nil {
			t.Fatal(err)
		}
		for _, l := range strings.Split(strings.TrimSpace(string(b)), "\n") {
			if l != "" && l[0] != '%' {
				out = append(out, strings.Fields(strings.ReplaceAll(l, ",", " ")))
			}
		}
		return out
	}
	for name, epochs := range map[string]int{
		"pppar-l6": 1183, "pppar-gap": 981, "rtk-1hz": 898, "rtk-gap": 840, "dgps-average": 300, "movingbase": 300, "single": 300,
	} {
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			dir, src := t.TempDir(), filepath.Join(golden, name)
			c, _, err := config.Load(filepath.Join(src, "run.conf"), config.Rtkrcv)
			if err != nil {
				t.Fatal(err)
			}
			for _, p := range []*string{&c.Files.SatAnt, &c.Files.RcvAnt} {
				if *p != "" {
					*p = filepath.Join(data, "malib", *p)
				}
			}
			for i := range c.Server.Input {
				if p := &c.Server.Input[i].Path; *p != "" {
					*p = filepath.Join(src, *p)
				}
			}
			for i := range c.Server.Output {
				if p := &c.Server.Output[i].Path; *p != "" {
					*p = filepath.Join(dir, *p)
				}
			}
			s, err := Start(Options{Config: c, Virtual: true})
			if err != nil {
				t.Fatal(err)
			}
			<-s.Done()
			if err := s.Stop(); err != nil {
				t.Fatal(err)
			}
			for i, n := range s.Status().Counts {
				if n.Errors != 0 {
					t.Errorf("input%d の解読の誤り %d 件", i+1, n.Errors)
				}
			}
			got, want := rows(filepath.Join(dir, "out.pos")), rows(filepath.Join(src, "out.pos"))
			if len(got) != len(want) || len(got) != epochs {
				t.Fatalf("%d エポック、正解は %d エポック", len(got), len(want))
			}
			position := func(f []string) coord.ECEF {
				var v [3]float64
				for i := range v {
					v[i], _ = strconv.ParseFloat(f[2+i], 64)
				}
				if c.Output.Format == config.FormatENU { // 基線のベクトル
					return v
				}
				return coord.Geodetic{Lat: v[0] * coord.Deg, Lon: v[1] * coord.Deg, H: v[2]}.ECEF()
			}
			largest := 0.0
			for i, w := range want {
				g := got[i]
				d := position(g).Sub(position(w)).Norm()
				largest = math.Max(largest, d)
				if g[0] != w[0] || g[1] != w[1] || g[5] != w[5] || g[6] != w[6] || !(d <= 0.5e-3) {
					t.Fatalf("%d エポック目、位置の差 %g m\n%v\n%v", i+1, d, g, w)
				}
			}
			t.Logf("位置の差の最大 %g m", largest)
		})
	}
}
