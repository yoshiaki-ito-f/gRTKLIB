package postproc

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

// TestGolden は、単独測位の結果を、MALIB の rnx2rtkp の結果と全エポック比べる。
func TestGolden(t *testing.T) {
	golden, data := os.Getenv("MALIB_GOLDEN"), os.Getenv("MALIB_DATA")
	if golden == "" || data == "" {
		t.Skip("正解データか検証データがありません(MALIB_GOLDEN と MALIB_DATA で場所を指定できます)")
	}
	for name, in := range map[string][]string{
		"single-tid1":        {"TID100AUS_R_20262170000_01D_30S_MO.rnx", "BRDC00IGS_R_20262170000_01D_MN.rnx"},
		"single-rinex2-gode": {"gode2170.26o", "BRDC00IGS_R_20262170000_01D_MN.rnx"},
		"single-rinex4-dae2": {"DAE200KOR_R_20262170000_01D_30S_MO.rnx", "BRD400DLR_S_20262170000_01D_MN.rnx"},
	} {
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			c, _, err := config.Load(filepath.Join(golden, name, "run.conf"), config.Rnx2rtkp)
			if err != nil {
				t.Fatal(err)
			}
			c.Output.Stat = config.StatResidual
			dir := t.TempDir()
			msg, err := run(t, dir, &Job{Config: c, End: day.Add(6 * 3600), Inputs: []string{
				filepath.Join(data, "igs", in[0]), filepath.Join(data, "igs", in[1])}})
			if err != nil {
				t.Fatalf("%v\n%s", err, msg)
			}
			rows := func(path string) (out [][]string) {
				b, err := os.ReadFile(path)
				if err != nil {
					t.Fatal(err)
				}
				for _, l := range strings.Split(strings.TrimSpace(string(b)), "\n") {
					if l[0] != '%' {
						out = append(out, strings.Fields(strings.ReplaceAll(l, ",", " ")))
					}
				}
				return out
			}
			got, want := rows(filepath.Join(dir, "out", "a.pos")), rows(filepath.Join(golden, name, "out.pos"))
			if len(got) != len(want) || len(got) != 721 {
				t.Fatalf("%d エポック、正解は %d エポック", len(got), len(want))
			}
			position := func(f []string) coord.ECEF {
				var v [3]float64
				for i := range v {
					v[i], _ = strconv.ParseFloat(f[2+i], 64)
				}
				return coord.Geodetic{Lat: v[0] * coord.Deg, Lon: v[1] * coord.Deg, H: v[2]}.ECEF()
			}
			largest := 0.0
			for i := range got {
				g, w := got[i], want[i]
				d := position(g).Sub(position(w)).Norm()
				largest = max(largest, d)
				if g[0] != w[0] || g[1] != w[1] || g[5] != w[5] || g[6] != w[6] || !(d <= 0.5e-3) {
					t.Fatalf("%d エポック目、位置の差 %g m\n%v\n%v", i+1, d, g, w)
				}
			}
			t.Logf("位置の差の最大 %g m", largest)
			compareStat(t, rows(filepath.Join(dir, "out", "a.pos.stat")), rows(filepath.Join(golden, name, "out.pos.stat")))
		})
	}
}

// compareStat は、統計の数値が、書式の最終桁の2つ分以内で一致するかどうかを調べる。
func compareStat(t *testing.T, got, want [][]string) {
	t.Helper()
	if len(got) != len(want) {
		t.Fatalf("統計 %d 行、正解は %d 行", len(got), len(want))
	}
	for i, w := range want {
		g := got[i]
		if len(g) != len(w) {
			t.Fatalf("統計の %d 行目の項目数\n%v\n%v", i+1, g, w)
		}
		for k := range w {
			if g[k] == w[k] {
				continue
			}
			_, digits, _ := strings.Cut(w[k], ".")
			a, e1 := strconv.ParseFloat(g[k], 64)
			b, e2 := strconv.ParseFloat(w[k], 64)
			if e1 != nil || e2 != nil || digits == "" || math.Abs(a-b) > 2.1*math.Pow10(-len(digits)) {
				t.Fatalf("統計の %d 行目の %d 番目\n%v\n%v", i+1, k+1, g, w)
			}
		}
	}
}
