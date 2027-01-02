package postproc

import (
	"errors"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits/bitstest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

var (
	site = coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}
	day  = enginetest.T0
)

const header = "     3.04           %-20s%-20sRINEX VERSION / TYPE\n%s%-60sEND OF HEADER\n"

// navFile は、試験用の衛星の放送暦を、基準時刻を shift 秒ずらして書く。
func navFile(shift float64) string {
	var s strings.Builder
	iono := "GPSA "
	for _, v := range enginetest.Iono[:4] {
		iono += fmt.Sprintf("%12.4E", v)
	}
	iono = fmt.Sprintf("%-60sIONOSPHERIC CORR\nGPSB ", iono)
	for _, v := range enginetest.Iono[4:] {
		iono += fmt.Sprintf("%12.4E", v)
	}
	a, b, _ := strings.Cut(iono, "\n")
	fmt.Fprintf(&s, header, "N: GNSS NAV DATA", "M: MIXED", a+"\n"+fmt.Sprintf("%-60sIONOSPHERIC CORR\n", b), "")
	eph := enginetest.Constellation().Eph
	for i := range eph {
		e := &eph[i]
		toe := e.Toe.Add(shift)
		week, toes := toe.GPS()
		if e.Sat.System() == gnss.Galileo {
			e.TGD[0], e.TGD[1] = -5e-9, -6e-9
		}
		v := []float64{e.F0, e.F1, e.F2, float64(e.IODE), 0, 0, e.M0, 0, e.E, 0, math.Sqrt(e.A), toes, 0, e.OMG0, 0,
			e.I0, 0, e.Omega, 0, 0, float64(e.Code), float64(week), 0, 2, 0, e.TGD[0], float64(e.IODC), toes - 60, 4, 0, 0}
		if e.Sat.System() == gnss.Galileo {
			v[26], v[28] = e.TGD[1], 0
		}
		s.WriteString(e.Sat.String() + " " + strings.NewReplacer("/", " ", ":", " ").Replace(toe.Format(0)))
		for i, x := range v {
			if i >= 3 && (i-3)%4 == 0 {
				s.WriteString("\n    ")
			}
			fmt.Fprintf(&s, "%19.12E", x)
		}
		s.WriteString("\n")
	}
	return s.String()
}

// obsFile は、T0 の from 秒後から30秒おきに n エポックの観測を書く。
func obsFile(from float64, n int) string {
	var s strings.Builder
	types := ""
	for _, c := range "GE" {
		types += fmt.Sprintf("%-60sSYS / # / OBS TYPES\n", string(c)+"    4 C1C L1C D1C S1C")
	}
	fmt.Fprintf(&s, header, "OBSERVATION DATA", "M", types, "")
	for i := range n {
		t := day.Add(from + float64(i)*30)
		obs := enginetest.Observe(enginetest.Constellation(), site.ECEF(), [3]float64{}, t, 1000, 12)
		c := t.Calendar()
		fmt.Fprintf(&s, "> %04d %02d %02d %02d %02d%11.7f  0%3d\n", c.Year, c.Month, c.Day, c.Hour, c.Min, c.Sec, len(obs))
		for _, o := range obs {
			fmt.Fprintf(&s, "%v%14.3f  %14.3f  %14.3f  %14.3f  \n", o.Sat, o.Signal[0].Range, o.Signal[0].Range*gnss.FreqL1/coord.C, o.Signal[0].Doppler, 45.0)
		}
	}
	return s.String()
}

// ssrFile は、RTCM3 の符号バイアスを、T0 の from 秒後から60秒おきに n 個書く。
func ssrFile(from, n int) string {
	var b []byte
	_, tow := day.GPS()
	for i := range n {
		w := new(bitstest.Writer).Put(12, 1059, 20, int(tow)+from+60*i, 4, 2, 1, 0, 4, 7, 20, 0, 6, 1, 6, 4)
		b = append(b, w.Put(5, 1, 5, 7, 14, 150).RTCM3()...)
	}
	return string(b)
}

// write は、名前と内容の組を新しいディレクトリーに書く。
func write(t *testing.T, files map[string]string) string {
	t.Helper()
	dir := t.TempDir()
	for name, s := range files {
		if err := os.WriteFile(filepath.Join(dir, name), []byte(s), 0o600); err != nil {
			t.Fatal(err)
		}
	}
	return dir
}

func options() *config.Config {
	c := config.DefaultNoFile()
	c.Mode, c.Systems = config.Single, gnss.GPS|gnss.Galileo
	c.Iono, c.Trop = config.IonoBroadcast, config.TropSaastamoinen
	return c
}

// run は、dir のファイルを入力にして処理し、標準エラー出力を返す。表示の中の dir は取り除く。
func run(t *testing.T, dir string, j *Job, inputs ...string) (string, error) {
	t.Helper()
	var stderr strings.Builder
	if j.Config == nil {
		j.Config = options()
	}
	for _, p := range inputs {
		j.Inputs = append(j.Inputs, filepath.Join(dir, p))
	}
	j.Program, j.Output, j.Stderr = "test", filepath.Join(dir, "out", "a.pos"), &stderr
	err := j.Run()
	return strings.ReplaceAll(stderr.String(), dir+"/", ""), err
}

func TestRun(t *testing.T) {
	dir := write(t, map[string]string{"rover.obs": obsFile(0, 5), "a.nav": navFile(0), "b.rtcm3": ssrFile(0, 3)})
	c := options()
	c.Output.Stat = config.StatResidual
	msg, err := run(t, dir, &Job{Config: c, Start: day.Add(30), End: day.Add(90)}, "rover.obs", "a.nav", "b.rtcm3")
	if err != nil || msg != "" {
		t.Fatalf("%v\n%s", err, msg)
	}
	b, err := os.ReadFile(filepath.Join(dir, "out", "a.pos"))
	if err != nil {
		t.Fatal(err)
	}
	var lines []string
	for _, l := range strings.Split(strings.TrimSpace(string(b)), "\n") {
		if l[0] != '%' {
			lines = append(lines, l)
		}
	}
	if len(lines) != 3 || !strings.Contains(string(b), "% program    : test\n") {
		t.Fatalf("%s", b)
	}
	for _, l := range lines {
		var week, q int
		var tow, lat, lon, h float64
		if _, err := fmt.Sscan(l, &week, &tow, &lat, &lon, &h, &q); err != nil {
			t.Fatal(err)
		}
		pos := coord.Geodetic{Lat: lat * coord.Deg, Lon: lon * coord.Deg, H: h}.ECEF()
		if d := pos.Sub(site.ECEF()).Norm(); d > 0.01 || q != 5 {
			t.Errorf("誤差 %g m: %s", d, l)
		}
	}
	stat, err := os.ReadFile(filepath.Join(dir, "out", "a.pos.stat"))
	if err != nil || strings.Count(string(stat), "$POS,") != 3 || !strings.Contains(string(stat), "$SAT,") {
		t.Errorf("%v\n%s", err, stat)
	}
}

func TestInputCheck(t *testing.T) {
	const day2 = 86400
	files := map[string]string{
		"rover.obs": obsFile(0, 5), "base.obs": strings.ReplaceAll(obsFile(0, 3), "> 2026 08 05", "> 2026 08 06"), "empty.obs": "", "bad.obs": "RINEXではない\n",
		"a.nav": navFile(0), "other.nav": navFile(2 * day2), "part.nav": navFile(7210),
		"a.rtcm3": ssrFile(0, 3), "other.rtcm3": ssrFile(day2, 3), "part.rtcm3": ssrFile(0, 1),
		"x_20260101.rtcm3": ssrFile(0, 3), "none.rtcm3": "\x00\x00\x00",
		"a.sp3": "", "mask.txt": "",
	}
	period := "処理期間 2026/08/05 00:00:00 - 2026/08/05 00:02:00"
	outside := func(what, file string) string { return "error: " + what + "が処理期間外です: " + file + "\n" }
	for name, c := range map[string]struct {
		in   string
		job  Job
		set  func(*config.Config)
		want []string // すべて表示されること
		ok   bool     // 警告だけで続けること
	}{
		"無いファイルをまとめて表示": {in: "no.obs no.nav no.l6 no.rtcm3 no.sp3", want: []string{
			"error: ローバーの観測ファイルがありません: no.obs\n", "error: 放送暦ファイルがありません: no.nav\n",
			"error: L6ファイルがありません: no.l6\n", "error: RTCM3ファイルがありません: no.rtcm3\n", "error: 精密暦ファイルがありません: no.sp3\n"}},
		"基準局が無い":      {in: "rover.obs no.obs a.nav", want: []string{"error: 基準局の観測ファイルがありません: no.obs\n"}},
		"空のファイル":      {in: "rover.obs empty.obs a.nav a.sp3", want: []string{"error: 基準局の観測ファイルが空です: empty.obs\n", "error: 精密暦ファイルが空です: a.sp3\n"}},
		"読めないファイル":    {in: "rover.obs bad.obs a.nav", want: []string{"error: RINEXファイルが読めません: bad.obs: "}},
		"設定のファイルが無い":  {in: "rover.obs a.nav", set: func(c *config.Config) { c.Files.EOP, c.Files.Iono = "no.erp", "no.ionex" }, want: []string{"error: ERPファイルがありません: no.erp\n", "error: IONEXファイルがありません: no.ionex\n"}},
		"* に当てはまらない":  {in: "rover.obs a.nav no*.l6", want: []string{"error: L6ファイルがありません: no*.l6\n"}},
		"放送暦が別の日":     {in: "rover.obs other.nav", want: []string{outside("放送暦ファイル", "other.nav") + "       ファイル 2026/08/06 ", period}},
		"基準局が別の日":     {in: "rover.obs base.obs a.nav", want: []string{outside("基準局の観測ファイル", "base.obs"), "ファイル 2026/08/06 00:00:00 - 2026/08/06 00:01:00\n", period}},
		"補正が別の日":      {in: "rover.obs a.nav other.rtcm3", want: []string{outside("RTCM3ファイル", "other.rtcm3"), "ファイル 2026/08/06 00:00:00 - 2026/08/06 00:02:00\n", period}},
		"代替の補正が別の日":   {in: "rover.obs a.nav", job: Job{SubstituteSSR: "other.rtcm3"}, want: []string{outside("RTCM3ファイル", "other.rtcm3")}},
		"代替の補正の種類":    {in: "rover.obs a.nav", job: Job{SubstituteSSR: "a.nav"}, want: []string{"error: 代替の補正は、拡張子が .l6 か .rtcm3 のファイルで指定してください: a.nav\n"}},
		"観測が期間外":      {in: "rover.obs a.nav", job: Job{Start: day.Add(day2), End: day.Add(day2 + 60)}, want: []string{outside("ローバーの観測ファイル", "rover.obs"), "ファイル 2026/08/05 00:00:00 - 2026/08/05 00:02:00\n", "処理期間 2026/08/06 00:00:00 - 2026/08/06 00:01:00\n"}},
		"観測の合間だけの期間":  {in: "rover.obs a.nav", job: Job{Start: day.Add(5), End: day.Add(10)}, want: []string{"error: ローバーの観測ファイルに、処理期間 "}},
		"別の日を2つ同時に":   {in: "rover.obs base.obs other.nav", want: []string{outside("基準局の観測ファイル", "base.obs"), outside("放送暦ファイル", "other.nav")}},
		"補正の無い補正ファイル": {in: "rover.obs a.nav none.rtcm3", want: []string{"error: RTCM3ファイルに補正がありません: none.rtcm3\n"}},
		"放送暦の指定なし":    {in: "rover.obs", want: []string{"error: 放送暦がありません"}},
		"観測の指定なし":     {in: "a.nav", want: []string{"error: ローバーの観測がありません"}},
		"入力なし":        {want: []string{"error: 入力ファイルがありません"}},
		"期間が逆":        {in: "rover.obs a.nav", job: Job{Start: day.Add(60), End: day}, want: []string{"error: 処理期間の終わりが始まりより前です"}},
		"日付の記号に期間なし":  {in: "rover.obs %Y.nav", want: []string{"error: 入力のファイル名に日付の記号"}},
		"未対応の形式":      {in: "rover.obs a.nav a.sbs a.stat", want: []string{"error: SBASの補正ファイルにはまだ対応していません: a.sbs\n", "error: 局所補正ファイルにはまだ対応していません: a.stat\n"}},
		"観測の後ろが足りない":  {in: "rover.obs a.nav", job: Job{End: day.Add(600)}, ok: true, want: []string{"warning: ローバーの観測ファイルが 2026/08/05 00:02:30 - 2026/08/05 00:10:00 の分だけ足りません: rover.obs\n"}},
		"放送暦の前が足りない":  {in: "rover.obs part.nav", ok: true, want: []string{"warning: 放送暦ファイルが 2026/08/05 00:00:00 - 2026/08/05 00:00:0"}},
		"補正の後ろが足りない":  {in: "rover.obs a.nav part.rtcm3", ok: true, want: []string{"warning: RTCM3ファイルが 2026/08/05 00:01:00 - 2026/08/05 00:02:00 の分だけ足りません: part.rtcm3\n"}},
		"ファイル名の日付が違う": {in: "rover.obs a.nav x_20260101.rtcm3", ok: true, want: []string{"warning: RTCM3ファイルのファイル名の日付が、", ": x_20260101.rtcm3\n"}},
		"問題なし":        {in: "rover.obs a.nav a.rtcm3", ok: true},
		"補正と後ろ向き": {in: "rover.obs a.nav a.rtcm3", set: func(c *config.Config) {
			c.Mode, c.NumFreq, c.Iono, c.Direction = config.PPPKinematic, 2, config.IonoEstimate, config.Combined
		}, want: []string{"error: RTCM3ファイルの補正は時刻順にしか使えないため、pos1-soltype は forward にしてください: a.rtcm3\n"}},
		"基準局の指定なし":    {in: "rover.obs a.nav", set: func(c *config.Config) { c.Mode = config.Kinematic }, want: []string{"error: 相対測位には、ローバーの後に、基準局の観測ファイルを指定してください\n"}},
		"基準局の位置なし":    {in: "rover.obs rover.obs a.nav", set: func(c *config.Config) { c.Mode, c.NumFreq, c.Antenna[1].PosType = config.Kinematic, 1, config.PosXYZ }, ok: true, want: []string{"warning: 基準局の位置が得られないため、単独測位の平均(緯度 38.2", "ant2-pos1 から ant2-pos3 に座標がありません\n"}},
		"期間の指定だけで読める": {in: "rover.obs %Y*.nav", job: Job{Start: day}, want: []string{"error: 放送暦ファイルがありません: 2026*.nav\n"}},
	} {
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			used := map[string]string{}
			for n, s := range files {
				if strings.Contains(c.in+" "+c.job.SubstituteSSR, n) {
					used[n] = s
				}
			}
			dir := write(t, used)
			j := c.job
			j.Config = options()
			if c.set != nil {
				c.set(j.Config)
			}
			if j.SubstituteSSR != "" {
				j.SubstituteSSR = filepath.Join(dir, j.SubstituteSSR)
			}
			msg, err := run(t, dir, &j, strings.Fields(c.in)...)
			for _, w := range c.want {
				if !strings.Contains(msg, w) {
					t.Errorf("次の表示がありません: %s", w)
				}
			}
			if c.ok != (err == nil) || !c.ok && !errors.Is(err, ErrInput) {
				t.Errorf("誤り %v", err)
			}
			if _, err := os.Stat(filepath.Join(dir, "out")); (err == nil) != c.ok {
				t.Errorf("出力先の状態: %v", err)
			}
			if len(c.want) == 0 && msg != "" || c.ok && strings.Contains(msg, "error") || t.Failed() {
				t.Errorf("表示:\n%s", msg)
			}
		})
	}
}

// TestPPPCheck は、PPP で使えない設定を測位の前に断り、足りない情報を警告することを確かめる。
func TestPPPCheck(t *testing.T) {
	for name, c := range map[string]struct {
		set    func(*config.Config)
		filter int
		want   string // 空なら誤りにならない
	}{
		"1周波":      {set: func(c *config.Config) { c.NumFreq = 1 }, want: "2つ以上の周波数"},
		"電離層なし":    {set: func(c *config.Config) { c.Iono = config.IonoOff }, want: "pos1-ionoopt"},
		"出力先が無い":   {filter: 1, want: "file-pppkf"},
		"PPP ではない": {set: func(c *config.Config) { c.Mode = config.Single }, filter: 1, want: "PPP のモードでだけ"},
		"足りない情報": {set: func(c *config.Config) {
			c.Tide, c.Files.BLQ, c.Antenna[0].Type = config.TideOcean, "blq", "NONE"
		}},
	} {
		t.Run(name, func(t *testing.T) {
			dir := write(t, map[string]string{"rover.obs": obsFile(0, 5), "a.nav": navFile(0), "ocean.blq": "$$ 空\n", "a.atx": "     1.4            M                                       ANTEX VERSION / SYST\nA                                                           PCV TYPE / REFANT\n                                                            END OF HEADER\n"})
			o := options()
			o.Mode, o.NumFreq, o.Iono, o.Trop = config.PPPKinematic, 2, config.IonoEstimate, config.TropZTD
			if c.set != nil {
				c.set(o)
			}
			if o.Files.BLQ != "" {
				o.Files.BLQ, o.Files.SatAnt, o.Files.RcvAnt = filepath.Join(dir, "ocean.blq"), filepath.Join(dir, "a.atx"), filepath.Join(dir, "a.atx")
			}
			msg, err := run(t, dir, &Job{Config: o, FilterLevel: c.filter}, "rover.obs", "a.nav")
			if c.want != "" {
				if err == nil || !strings.Contains(err.Error(), c.want) {
					t.Errorf("誤り %v", err)
				}
				return
			}
			for _, w := range []string{"warning: 海洋荷重ファイルに観測点 ", "warning: 衛星アンテナの情報が ", "warning: 受信機のアンテナ \"NONE\" がない"} {
				if err != nil || !strings.Contains(msg, w) {
					t.Errorf("誤り %v、%q がありません:\n%s", err, w, msg)
				}
			}
		})
	}
}

func TestReplaceTime(t *testing.T) {
	at := gtime.Date(2026, 8, 5, 14, 47, 9)
	for in, want := range map[string]string{
		"a.obs": "a.obs", "%Y%m%d_%h%M%S": "20260805_144709", "%y%n%H": "26217o", "%W%D": "24303", "%ha%hb%hc%t": "12121245",
	} {
		if got := replaceTime(in, at); got != want {
			t.Errorf("%s: %s、正しくは %s", in, got, want)
		}
	}
	if got := replaceTime("%Y", gtime.Time{}); got != "%Y" {
		t.Error(got)
	}
	got := replacePeriod("%d%H.l6", at, at.Add(10*3600))
	if len(got) != 11 || got[0] != "05o.l6" || got[10] != "06a.l6" {
		t.Errorf("%v", got)
	}
	if got := replacePeriod("%n.nav", at, at.Add(86400)); !slices.Equal(got, []string{"217.nav", "218.nav"}) {
		t.Errorf("%v", got)
	}
}

func TestExpand(t *testing.T) {
	dir := write(t, map[string]string{"b1.obs": "", "A1.OBS": "", "a1.nav": "", ".a.obs": ""}) + "/"
	for in, want := range map[string][]string{
		"*.obs": {"A1.OBS", "b1.obs"}, "a*": {"A1.OBS", "a1.nav"}, "a*1*v": {"a1.nav"}, "no*": nil, "no.obs": {"no.obs"},
	} {
		got := expand(dir + in)
		for i := range got {
			got[i] = strings.TrimPrefix(got[i], dir)
		}
		if !slices.Equal(got, want) {
			t.Errorf("%s: %v、正しくは %v", in, got, want)
		}
	}
	for _, c := range []struct {
		name, pattern string
		want          bool
	}{{"abc", "a*c", true}, {"ab", "ab*b", false}, {"abab", "*ab", true}, {"aa", "a*a*a", false}, {"", "*", true}} {
		if match(c.name, c.pattern) != c.want {
			t.Errorf("%q と %q", c.name, c.pattern)
		}
	}
}

func TestDateOfName(t *testing.T) {
	for in, want := range map[string]string{
		"PRN204L6QZS_20260805000000.l6": "2026/08/05", "2026217L.209.l6": "2026/08/05", "STR1_20262170000_01H.rtcm3": "2026/08/05",
		"a.l6": "", "x2026999.l6": "",
	} {
		d, ok := dateOfName(in)
		if ok != (want != "") || ok && !strings.HasPrefix(d.Format(0), want) {
			t.Errorf("%s: %v %v", in, d.Format(0), ok)
		}
	}
}
