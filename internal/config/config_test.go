package config

import (
	"bytes"
	"errors"
	"math"
	"os"
	"reflect"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

func read(t *testing.T, text string, cmd Command) (*Config, []Warning) {
	t.Helper()
	c := Default()
	w, err := c.Read(strings.NewReader(text), "t.conf", cmd)
	if err != nil {
		t.Fatal(err)
	}
	return c, w
}

func TestTable(t *testing.T) {
	both, srv := 0, 0
	for _, it := range Items() {
		if it.rtkrcvOnly() {
			srv++
		} else {
			both++
		}
		if it.rad && it.Unit != "deg" {
			t.Errorf("%s: 単位が度ではありません", it.Name)
		}
	}
	if both != 193 || srv != 53 { // MALIB の189件と、加えた pos1-tropmapf、pos2-arpartial、pos2-arsession、pos2-nlos
		t.Errorf("共通 %d 件、rtkrcv 固有 %d 件", both, srv)
	}
}

// TestEveryFieldBound は、Config のすべての値がどれか1つの項目に結び付くことを確かめる。
func TestEveryFieldBound(t *testing.T) {
	var count func(reflect.Type) int
	count = func(typ reflect.Type) int {
		switch typ {
		case reflect.TypeFor[SatOverrides](), reflect.TypeFor[gnss.SNRMask](), reflect.TypeFor[[gnss.MaxBands][17]float64]():
			return 1
		}
		switch typ.Kind() {
		case reflect.Struct:
			n := 0
			for i := range typ.NumField() {
				n += count(typ.Field(i).Type)
			}
			return n
		case reflect.Array:
			return typ.Len() * count(typ.Elem())
		}
		return 1
	}
	if n := count(reflect.TypeFor[Config]()); n != len(Items()) {
		t.Errorf("欄が %d 個、項目が %d 件", n, len(Items()))
	}
}

func TestDefaults(t *testing.T) {
	c := Default()
	if c.Mode != Single || c.Systems != gnss.GPS || math.Abs(c.ElMask-15*coord.Deg) > 1e-15 ||
		c.AR.Threshold != [4]float64{0.9999, 0.25, 0.1, 0.05} || c.Noise.CodePhase != [2]float64{100, 100} ||
		!c.Output.Calendar || !c.Output.Header || c.Output.TimeDigits != 3 || c.Server.Password != "admin" ||
		c.Server.Input[0].SSR != SSROff || c.Server.Input[2].SSR != SSRSub || c.Clock.Prn[6] != 3 {
		t.Errorf("%+v", c)
	}
	n := DefaultNoFile()
	if n.Mode != Kinematic || n.Systems != gnss.GPS|gnss.GLONASS || n.Output.Calendar ||
		n.Antenna[1].PosType != PosSingle || n.Files.Trace != "rnx2rtkp.trace" {
		t.Errorf("%+v", n)
	}
	// 既定値がそのまま書き戻せること。
	for _, it := range Items() {
		if got := c.format(it)[0]; it.Kind != "string" && it.Kind != "snr_table" && got != it.Default {
			t.Errorf("%s: %q、表は %q", it.Name, got, it.Default)
		}
	}
}

func TestRead(t *testing.T) {
	c, w := read(t, "\ufeff# 見出し\r\n"+`
pos1-posmode       =ppp-kine   # (0:single,1:dgps)
pos1-elmask        =10
pos1-navsys        =25
pos1-frequency     =4
pos1-exclsats      =G01 +E05 C03
pos1-snrmask_L1    =10,20,30
pos1-snrwthres_gps =1C=30,31,32
pos1-snrwthres_gps =2W=20
pos1-snrwthres_gps =1C=40,41
pos2-siggpsIIF     =L1C/A-L2
pos2-maxbiasdt     =600.5
pos2-maskobj       =STVX
ant1-postype       =xyz
ant1-pos1          =-3957240.1233
ant1-antdelu       =1.5
out-fieldsep       =\t
file-satantfile    =../data/a b=c.atx
pos1-ionoopt       = 5
inpstr1-type       =file
`, Rnx2rtkp)
	if len(w) != 1 || w[0].Line != 20 {
		t.Errorf("%v", w) // 空白で始まる列挙値だけが警告になる
	}
	if c.Mode != PPPKinematic || math.Abs(c.ElMask-10*coord.Deg) > 1e-15 || c.NumFreq != 4 ||
		c.Systems != gnss.GPS|gnss.Galileo|gnss.QZSS || c.SNRMask[0] != (gnss.SNRMask{10, 20, 30}) ||
		c.Signals.GPSIIF != GPSL1CAL2 || c.Bias.MaxAge != 600.5 || c.MaskObj != "STVX" ||
		c.Antenna[0].Delta != (coord.ENU{0, 0, 1.5}) || c.Output.Separator() != "\t" ||
		c.Files.SatAnt != "../data/a b=c.atx" || c.Iono != IonoOff || c.Server.Input[0].Type != StreamSerial {
		t.Errorf("%+v", c)
	}
	sel := c.Selection()
	e5, c3 := gnss.NewSat(gnss.Galileo, 5), gnss.NewSat(gnss.BeiDou, 3)
	if sel.Override[1] != gnss.Exclude || sel.Override[e5] != gnss.Include || sel.Override[c3] != gnss.Exclude {
		t.Error("衛星の除外")
	}
	if r, ok := c.Antenna[0].Fixed(); !ok || r[0] != -3957240.1233 {
		t.Error(r, ok)
	}
	if g := c.Weight(gnss.GPS).Threshold; g[0] != [17]float64{40, 41} || g[1][0] != 20 {
		t.Error(g[:2])
	}
}

func TestReadWarnings(t *testing.T) {
	d := Default()
	for _, s := range []string{
		"pos1-elmask", "pos1", "pos1=3", "pos1-elmask=1abc", "pos1-elmask=", "pos1-elmask=nan", "pos1-elmask=inf",
		"pos2-niter=1.5", "pos2-niter=99999999999", "pos1-posmode=kine", "pos1-posmode=9", "pos1-navsys=-1",
		"pos1-snrmask_L1=1,x", "pos1-snrwthres_gps=9Z=1", "pos1-snrwthres_gps=1C", "pos1-snrwthres_gps=1C=a",
		"pos2-arfilter=on", "pos1-tidecorr=", "console-passwd",
	} {
		c, w := read(t, s, Rnx2rtkp)
		if len(w) != 1 || w[0].Line != 1 || w[0].String() == "" {
			t.Errorf("%q: %v", s, w)
		}
		if *c != *d {
			t.Errorf("%q: 値が変わっています", s)
		}
	}
	// 値を採ったうえで知らせるもの。
	c, w := read(t, "pos1-exclsats=G01 Z99\npos2-maskobj=SQ\npos1-navsys=128\npos1-snrmask_L2=1,2,3,4,5,6,7,8,9,10", Rnx2rtkp)
	if len(w) != 4 || c.ExclSats[1] != gnss.Exclude || c.MaskObj != "SQ" || c.Systems != 128 || c.SNRMask[1][8] != 9 {
		t.Errorf("%v", w)
	}
	// 文字列が長すぎるときと文字コードの誤りは止める。
	for _, s := range []string{
		"pos2-maskobj=STVXS", "misc-pppopt=" + strings.Repeat("a", 256), "ant1-anttype=\xff",
		"pos1-exclsats=" + strings.Repeat("G01 ", 300) + "G01", "pos1-elmask=" + strings.Repeat("1", 1<<20),
	} {
		c := Default()
		if _, err := c.Read(strings.NewReader("pos1-elmask=5\n"+s), "t", Rnx2rtkp); err == nil {
			t.Errorf("%.30q: 誤りになりません", s)
		}
		if *c != *d {
			t.Errorf("%.30q: 失敗したのに値が変わっています", s)
		}
	}
	if err := d.Set("misc-pppopt", strings.Repeat("a", 256)); !errors.Is(err, ErrTooLong) {
		t.Error(err)
	}
}

func TestWriteRoundTrip(t *testing.T) {
	c := Default()
	// 全項目を既定値以外にする。
	for i, it := range Items() {
		var v string
		switch it.Kind {
		case "enum":
			for _, e := range it.Enum {
				if e.Name != it.Default {
					v = e.Name
				}
			}
		case "bitmask":
			v = "3"
		case "int":
			v = "7"
		case "float":
			v = "0.1234567" + string(rune('0'+i%10))
		case "snr_table":
			if err := c.Set(it.Name, map[string]string{"gps": "2L", "glo": "2P", "gal": "7Q", "qzs": "1E", "bds": "5P"}[it.each]+"=1.5,2"); err != nil {
				t.Fatal(err)
			}
			v = map[string]string{"gps": "1C", "glo": "1C", "gal": "1C", "qzs": "1L", "bds": "2I"}[it.each] + "=30,31.25"
		default:
			v = "x" + it.Name[len(it.Name)-1:]
			if strings.HasPrefix(it.Name, "pos1-snrmask") {
				v = "1,2.5,3"
			}
			if it.Name == "pos1-exclsats" {
				v = "G05 +R01 120"
			}
			if it.Name == "pos2-maskobj" {
				v = "ST"
			}
		}
		if err := c.Set(it.Name, v); err != nil {
			t.Fatalf("%s=%s: %v", it.Name, v, err)
		}
	}
	d := Default()
	for _, it := range Items() {
		if reflect.DeepEqual(c.format(it), d.format(it)) {
			t.Errorf("%s: 値が変わっていません", it.Name)
		}
	}
	var b, b2 bytes.Buffer
	if err := c.Write(&b, "試験", Rtkrcv); err != nil {
		t.Fatal(err)
	}
	g, w := read(t, b.String(), Rtkrcv)
	if len(w) != 0 {
		t.Errorf("%v", w)
	}
	if err := g.Write(&b2, "試験", Rtkrcv); err != nil || b.String() != b2.String() {
		t.Errorf("書いて読んで書くと変わります: %v", err)
	}
	for _, it := range Items() {
		x, _ := c.Get(it.Name)
		if y, _ := g.Get(it.Name); x != y {
			t.Errorf("%s: %q、書く前は %q", it.Name, y, x)
		}
	}
	// 共通の項目だけを既定値に戻す。
	g.ResetCommon()
	for _, it := range Items() {
		x, _ := map[bool]*Config{true: c, false: d}[it.rtkrcvOnly()].Get(it.Name)
		if y, _ := g.Get(it.Name); x != y {
			t.Errorf("戻した後の %s: %q、正解は %q", it.Name, y, x)
		}
	}
}

func TestWriteFormat(t *testing.T) {
	var b strings.Builder
	if err := Default().Write(&b, "", Rnx2rtkp); err != nil {
		t.Fatal(err)
	}
	for _, s := range []string{
		"pos1-posmode       =single     # (0:single,1:dgps,2:kinematic,",
		"pos1-elmask        =15         # (deg)\n",
		"stats-clkstab      =5e-12      # (s/s)\n",
		"pos1-snrwthres_gps =\n",
	} {
		if !strings.Contains(b.String(), s) {
			t.Errorf("%q がありません", s)
		}
	}
	if strings.Contains(b.String(), "inpstr") {
		t.Error("rtkrcv の項目があります")
	}
}

func TestCheck(t *testing.T) {
	c := Default()
	if err := c.Check(Rnx2rtkp); err != nil {
		t.Error(err)
	}
	if err := c.Check(Rtkrcv); err == nil || !strings.Contains(err.Error(), "inpstr1-format=ubx") ||
		strings.Contains(err.Error(), "inpstr2") {
		t.Error(err) // 既定の移動局は u-blox のシリアル接続
	}
	c.Set("pos1-ionoopt", "sbas")
	c.Set("pos1-dynamics", "ins")
	if err := c.Check(Rnx2rtkp); err == nil || strings.Count(err.Error(), "\n") != 1 {
		t.Error(err)
	}
}

// TestSampleFiles は、環境変数 MALIB_CONF に並べた MALIB の設定ファイルが
// 読めることを確かめ、警告を表示する。
func TestSampleFiles(t *testing.T) {
	files := strings.Fields(os.Getenv("MALIB_CONF"))
	if files == nil {
		t.Skip("MALIB_CONF に設定ファイルを指定してください")
	}
	for _, f := range files {
		c, w, err := Load(f, Rtkrcv)
		if err != nil {
			t.Errorf("%s: %v", f, err)
			continue
		}
		for _, x := range w {
			t.Log(x)
		}
		t.Log(f, len(w), "件の警告", c.Check(Rnx2rtkp), c.Check(Rtkrcv))
	}
}

func FuzzRead(f *testing.F) {
	f.Add("pos1-posmode=ppp-kine\npos1-snrwthres_gps=1C=1,2\n")
	f.Add("pos1-exclsats=G01 +C05\n=\n#\npos2-maskobj=S")
	f.Fuzz(func(t *testing.T, s string) {
		c := Default()
		if _, err := c.Read(strings.NewReader(s), "f", Rtkrcv); err != nil {
			return
		}
		var a, b bytes.Buffer
		c.Write(&a, "", Rtkrcv)
		d := Default()
		if _, err := d.Read(bytes.NewReader(a.Bytes()), "g", Rtkrcv); err != nil {
			t.Fatalf("書いたものが読めません: %v", err)
		}
		d.Write(&b, "", Rtkrcv)
		if a.String() != b.String() {
			t.Fatal("書いて読んで書くと変わります")
		}
	})
}

// TestSample は、配布する設定例を警告なしで読めることを確かめる。
func TestSample(t *testing.T) {
	c, warns, err := Load("../../conf/rnx2rtkp_ppp-ar_ionofree.conf", Rnx2rtkp)
	if err != nil || len(warns) > 0 {
		t.Fatal(err, warns)
	}
	if c.Mode != PPPKinematic || c.Iono != IonoFree || c.AR.Mode < ARContinuous || c.AR.MaxIter != 99 {
		t.Errorf("測位の種類 %v、電離層 %v、整数の決定 %+v", c.Mode, c.Iono, c.AR)
	}
}
