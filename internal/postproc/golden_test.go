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
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// goldenCase は、MALIB の rnx2rtkp と比べる1つのシナリオ。
type goldenCase struct {
	name       string
	inputs     []string
	end        gtime.Time
	epochs     int
	substitute string // 代替の補正
	filter     int    // 状態の記録の詳しさ
}

func goldenCases() []goldenCase {
	const nav, mizu = "igs/BRDC00IGS_R_20262170000_01D_MN.rnx", "igs/MIZU00JPN_R_20262170000_01D_30S_MO.rnx"
	single := func(name, obs, nav string) goldenCase {
		return goldenCase{name: name, inputs: []string{obs, nav}, end: day.Add(6 * 3600), epochs: 721}
	}
	const l6e, l6d = "malib/PRN204L6QZS_20260805000000.l6", "malib/PRN201L6QZS_20260805000000.l6"
	ppp := func(name string, minutes float64, epochs int, corrections ...string) goldenCase {
		return goldenCase{name: name, inputs: append([]string{mizu, nav}, corrections...), end: day.Add(minutes * 60), epochs: epochs}
	}
	sample := func(name string, minutes float64, epochs int) goldenCase {
		return goldenCase{name: name, end: gtime.Date(2024, 8, 22, 11, 0, 0).Add(minutes * 60), epochs: epochs, inputs: []string{
			"malib/MALIB_OSS_data_obsnav_240822-1100.obs", "malib/MALIB_OSS_data_obsnav_240822-1100.nav", "malib/2024235L.209.l6"}}
	}
	list := []goldenCase{
		single("single-tid1", "igs/TID100AUS_R_20262170000_01D_30S_MO.rnx", nav),
		single("single-rinex2-gode", "igs/gode2170.26o", nav),
		single("single-rinex4-dae2", "igs/DAE200KOR_R_20262170000_01D_30S_MO.rnx", "igs/BRD400DLR_S_20262170000_01D_MN.rnx"),
		sample("ppp-ar-sample", 70, 3595),
		sample("ppp-ar-sample-10min", 10, 596),
		ppp("ppp-ar-mizu", 120, 240, l6e, l6d),
		ppp("ppp-float-mizu", 120, 240, l6e, l6d),
		ppp("ppp-static-mizu", 120, 240, l6e, l6d),
		ppp("ppp-dualfreq-noionocorr-mizu", 120, 240, l6e, l6d),
		ppp("ppp-dynamics-mizu", 60, 120, l6e, l6d),
		ppp("ppp-fixed-mizu", 30, 60, l6e, l6d),
		ppp("ppp-car-instantaneous-mizu", 40, 80, l6e, l6d),
		ppp("ppp-sub-brdc-mizu", 40, 81),
		ppp("ppp-sub-rt-mizu", 40, 80),
	}
	station := func(site string) string { return "igs/" + site + "_R_20262170000_01D_30S_MO.rnx" }
	rtk := func(rover, base string, minutes float64, epochs int, names ...string) {
		for _, n := range names {
			list = append(list, goldenCase{name: n, inputs: []string{rover, base, nav}, end: day.Add(minutes * 60), epochs: epochs})
		}
	}
	tid1, str1, str2 := station("TID100AUS"), station("STR100AUS"), station("STR200AUS")
	const hz1, hz2 = "igs/STR1_1HZ_01H.rnx", "igs/STR2_1HZ_01H.rnx"
	rtk(tid1, str1, 360, 721, "rtk-tid1-str1", "static-tid1-str1", "dgps-tid1-str1", "fixed-tid1-str1", "rtk-allsys", "rtk-fixhold",
		"rtk-estiono", "rtk-backward", "rtk-combined")
	rtk(str2, str1, 360, 721, "rtk-str2-str1", "rtk-instantaneous", "movingbase-str2-str1")
	rtk(station("TKBG00JPN"), station("TSKB00JPN"), 360, 721, "rtk-tkbg-tskb")
	rtk(station("DAE200KOR"), station("DAEJ00KOR"), 360, 721, "rtk-dae2-daej")
	rtk(hz2, hz1, 60, 3600, "rtk-1hz-str2-str1", "rtk-dynamics")
	rtk(tid1, str1, 60, 121, "rtk-ionofree", "rtk-ztdgrad-tide", "rtk-antenna", "rtk-base-single", "rtk-base-rinexhead", "dgps-combined")
	rtk(tid1, str1, 60, 1, "static-combined-single", "static-backward-single")
	rtk(hz2, str1, 20, 1201, "rtk-age", "rtk-interp", "rtk-interp-backward")
	rtk(hz2, hz1, 10, 601, "rtk-dynamics-combined")
	rtk(str2, str1, 60, 121, "movingbase-length")
	list = append(list, ppp("ppp-backward-brdc-mizu", 40, 81), ppp("ppp-combined-brdc-mizu", 40, 81))
	for i := range list {
		switch c := &list[i]; c.name {
		case "ppp-ar-sample-10min", "ppp-ar-mizu":
			c.filter = 1
		case "ppp-sub-rt-mizu":
			c.substitute = l6e
		}
	}
	return list
}

// TestGolden は、測位の結果を、MALIB の rnx2rtkp の結果と全エポック比べる。
func TestGolden(t *testing.T) {
	golden, data := os.Getenv("MALIB_GOLDEN"), os.Getenv("MALIB_DATA")
	if golden == "" || data == "" {
		t.Skip("正解データか検証データがありません(MALIB_GOLDEN と MALIB_DATA で場所を指定できます)")
	}
	for _, x := range goldenCases() {
		name := x.name
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			c, _, err := config.Load(filepath.Join(golden, name, "run.conf"), config.Rnx2rtkp)
			if err != nil {
				t.Fatal(err)
			}
			c.Output.Stat = config.StatResidual
			dir := t.TempDir()
			j := &Job{Config: c, End: x.end, FilterLevel: x.filter}
			for _, p := range []*string{&c.Files.SatAnt, &c.Files.RcvAnt} { // 検証データの場所からの相対パス
				if *p != "" {
					*p = filepath.Join(data, *p)
				}
			}
			for _, p := range x.inputs {
				j.Inputs = append(j.Inputs, filepath.Join(data, p))
			}
			if x.substitute != "" {
				j.SubstituteSSR = filepath.Join(data, x.substitute)
			}
			c.Files.Filter = filepath.Join(dir, "a.kf")
			msg, err := run(t, dir, j)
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
			if len(got) != len(want) || len(got) != x.epochs {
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
				if name == "rtk-combined" && w[5] == "2" { // MALIB は、桁落ちした共分散を重みに使う(tools/golden/README.md)
					d = 0
				}
				largest = max(largest, d)
				if g[0] != w[0] || g[1] != w[1] || g[5] != w[5] || g[6] != w[6] || !(d <= 0.5e-3) {
					t.Fatalf("%d エポック目、位置の差 %g m\n%v\n%v", i+1, d, g, w)
				}
			}
			t.Logf("位置の差の最大 %g m", largest)
			compareStat(t, rows(filepath.Join(dir, "out", "a.pos.stat")), rows(filepath.Join(golden, name, "out.pos.stat")), c.Mode.Relative())
			if x.filter > 0 {
				compareFilter(t, c.Files.Filter, filepath.Join(golden, name, "out.kf"))
			}
		})
	}
}

// compareStat は、統計の数値が、書式の最終桁の2つ分以内で一致するかどうかを調べる。標準偏差は
// 比べない(tools/golden/README.md の合格基準)。
func compareStat(t *testing.T, got, want [][]string, relative bool) {
	t.Helper()
	if len(got) != len(want) {
		t.Fatalf("統計 %d 行、正解は %d 行", len(got), len(want))
	}
	for i, w := range want {
		g := got[i]
		// 軌道の無い衛星の電離層は、観測で更新されない初期値。MALIB は、1つ前の衛星のアンテナの
		// 補正を使って初期値を求める。
		if std, _ := strconv.ParseFloat(w[len(w)-1], 64); w[0] == "$ION" && std >= 60 {
			continue
		}
		if len(g) != len(w) {
			t.Fatalf("統計の %d 行目の項目数\n%v\n%v", i+1, g, w)
		}
		for k := range w {
			if g[k] == w[k] || !relative && (w[0] == "$POS" || w[0] == "$CLK") && k >= 7 {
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

// compareFilter は、状態の記録の値が、書式の最終桁の2つ分以内で一致するかどうかを調べる。
func compareFilter(t *testing.T, got, want string) {
	t.Helper()
	read := func(path string) (out [][]string) {
		b, err := os.ReadFile(path)
		if err != nil {
			t.Fatal(err)
		}
		for _, l := range strings.Split(strings.TrimSpace(string(b)), "\n") {
			out = append(out, strings.Split(l, ","))
		}
		return out
	}
	g, w := read(got), read(want)
	if len(g) != len(w) || strings.Join(g[0], ",") != strings.Join(w[0], ",") {
		t.Fatalf("状態の記録が %d 行、正解は %d 行。見出しは\n%v\n%v", len(g), len(w), g[0], w[0])
	}
	for i := 1; i < len(w); i++ {
		if g[i][0] != w[i][0] || g[i][1] != w[i][1] || len(g[i]) != len(w[i]) {
			t.Fatalf("状態の記録の %d 行目\n%v\n%v", i+1, g[i], w[i])
		}
		for k := 2; k < len(w[i]); k++ {
			if w[0][k] == "   TRP" { // MALIB は、天頂遅延の列に北の勾配を書く
				continue
			}
			a, _ := strconv.ParseFloat(strings.TrimSpace(g[i][k]), 64)
			b, err := strconv.ParseFloat(strings.TrimSpace(w[i][k]), 64)
			if err != nil || math.Abs(a-b) > 2.1e-3 {
				t.Fatalf("状態の記録の %d 行目の %s: %g、正解は %g", i+1, w[0][k], a, b)
			}
		}
	}
}
