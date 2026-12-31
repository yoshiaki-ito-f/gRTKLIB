// Package decodedump は、解読した観測、暦、補正を MALIB から作った正解データと同じ書式で書き出し、比べる。
package decodedump

import (
	"bufio"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// DataFile は、比較に使う入力ファイルを開く。置き場所は環境変数 MALIB_DATA で渡す。
// 指定が無ければ、その試験は飛ばす。
func DataFile(t *testing.T, name string) *os.File {
	t.Helper()
	dir := os.Getenv("MALIB_DATA")
	if dir == "" {
		t.Skip("検証データがありません(MALIB_DATA で場所を指定できます)")
	}
	f, err := os.Open(filepath.Join(dir, name))
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { f.Close() })
	return f
}

// Same は、書き出した解読結果が、MALIB の解読を書き出した name.jsonl と
// 1行ずつ同じかどうかを調べる。置き場所は環境変数 MALIB_GOLDEN_DECODE で渡す。
func Same(t *testing.T, name string, d *Dump) {
	t.Helper()
	dir := os.Getenv("MALIB_GOLDEN_DECODE")
	if dir == "" {
		t.Skip("解読の正解データがありません(MALIB_GOLDEN_DECODE で場所を指定できます)")
	}
	f, err := os.Open(filepath.Join(dir, name+".jsonl"))
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	got := strings.SplitAfter(d.String(), "\n")
	got = got[:len(got)-1]
	sc := bufio.NewScanner(f)
	sc.Buffer(nil, 1<<20)
	n, bad := 0, 0
	for ; sc.Scan(); n++ {
		g := "(なし)"
		if n < len(got) {
			g = strings.TrimSuffix(got[n], "\n")
		}
		if w := sc.Text(); g != w {
			if bad++; bad <= 3 {
				t.Errorf("%s:%d\n 結果 %s\n 正解 %s", name, n+1, g, w)
			}
		}
	}
	if sc.Err() != nil || n == 0 {
		t.Fatalf("%s: %d 行で読み終わりました: %v", name, n, sc.Err())
	}
	if bad > 0 || n != len(got) {
		t.Errorf("%s: %d 行のうち %d 行が不一致。結果は %d 行", name, n, bad, len(got))
	}
}

// Dump は、解読結果を正解データと同じ書式の JSON Lines で書き出す。
type Dump struct{ strings.Builder }

// hex は C の printf("%a") と同じ表記を返す。
func hex(v float64) string {
	s := strconv.FormatFloat(v, 'x', -1, 64)
	i := strings.IndexByte(s, 'p')
	if i >= 0 && len(s) == i+4 && s[i+2] == '0' {
		s = s[:i+2] + s[i+3:]
	}
	return s
}

func (d *Dump) time(key string, t gtime.Time) {
	fmt.Fprintf(d, `,"%s":[%d,"%s"]`, key, t.Sec, hex(t.Frac))
}

func (d *Dump) reals(key string, v ...float64) {
	fmt.Fprintf(d, `,"%s":[`, key)
	for i, x := range v {
		if i > 0 {
			d.WriteByte(',')
		}
		fmt.Fprintf(d, `"%s"`, hex(x))
	}
	d.WriteByte(']')
}

// Station は観測点の位置を書く。
func (d *Dump) Station(s *gnss.Station) {
	del := 0
	if s.DeltaECEF {
		del = 1
	}
	fmt.Fprintf(d, `{"type":"sta","deltype":%d`, del)
	d.reals("pos", s.Pos[:]...)
	d.reals("del", s.Delta[:]...)
	d.reals("hgt", s.Height)
	d.WriteString("}\n")
}

// Observation は1衛星の観測を書く。
func (d *Dump) Observation(o *gnss.Observation) {
	fmt.Fprintf(d, `{"type":"obs","sat":"%s","rcv":%d`, o.Sat, o.Rcv)
	d.time("t", o.Time)
	d.WriteString(`,"sig":[`)
	sep := ""
	for i, s := range o.Signal {
		if s.Code == 0 && s.Range == 0 && s.Phase == 0 {
			continue
		}
		fmt.Fprintf(d, `%s{"i":%d,"code":"%s","P":"%s","L":"%s","D":"%s","snr":%d,"lli":%d}`,
			sep, i, s.Code, hex(s.Range), hex(s.Phase), hex(float64(s.Doppler)), s.SNR, s.LLI)
		sep = ","
	}
	d.WriteString("]}\n")
}

// Ephemeris は放送暦を書く。
func (d *Dump) Ephemeris(e *navstore.Ephemeris) {
	fmt.Fprintf(d, `{"type":"eph","sat":"%s","iode":%d,"iodc":%d,"sva":%d,"svh":%d,"week":%d,"code":%d,"flag":%d,"etype":%d`,
		e.Sat, e.IODE, e.IODC, e.SVA, e.SVH, e.Week, e.Code, e.Flag, e.Type)
	d.time("toe", e.Toe)
	d.time("toc", e.Toc)
	d.time("ttr", e.Ttr)
	d.reals("orb", e.A, e.E, e.I0, e.OMG0, e.Omega, e.M0, e.DeltaN, e.OMGDot, e.IDot, e.Crc, e.Crs,
		e.Cuc, e.Cus, e.Cic, e.Cis, e.Toes, e.Fit, e.F0, e.F1, e.F2, e.ADot, e.NDot)
	d.reals("tgd", e.TGD[:]...)
	d.WriteString("}\n")
}

// GLOEphemeris は GLONASS の放送暦を書く。
func (d *Dump) GLOEphemeris(g *navstore.GLOEphemeris) {
	fmt.Fprintf(d, `{"type":"geph","sat":"%s","iode":%d,"frq":%d,"svh":%d,"flags":%d,"sva":%d,"age":%d`,
		g.Sat, g.IODE, g.FCN, g.SVH, g.Flags, g.SVA, g.Age)
	d.time("toe", g.Toe)
	d.time("tof", g.Tof)
	d.reals("pos", g.Pos[:]...)
	d.reals("vel", g.Vel[:]...)
	d.reals("acc", g.Acc[:]...)
	d.reals("clk", g.TauN, g.GammaN, g.DTauN)
	d.WriteString("}\n")
}

// Params は電離層と UTC の係数を書く。
func (d *Dump) Params(p *navstore.Params) {
	d.WriteString(`{"type":"ion"`)
	d.reals("gps", p.Iono.GPS[:]...)
	d.reals("gal", p.Iono.Galileo[:]...)
	d.reals("qzs", p.Iono.QZSS[:]...)
	d.reals("cmp", p.Iono.BeiDou[:]...)
	d.reals("utc_gps", p.UTC.GPS[:8]...)
	d.WriteString("}\n")
}

// SSR は軌道、時計、バイアスの補正を書く。
func (d *Dump) SSR(sat gnss.Sat, s *navstore.SSR) {
	fmt.Fprintf(d, `{"type":"ssr","sat":"%s","t0":[`, sat)
	for i, t := range s.Time {
		if i > 0 {
			d.WriteByte(',')
		}
		fmt.Fprintf(d, `[%d,"%s"]`, t.Sec, hex(t.Frac))
	}
	d.WriteString("]")
	d.reals("udi", s.Interval[:]...)
	refd := 0
	if s.RegionalDatum {
		refd = 1
	}
	fmt.Fprintf(d, `,"iod":[%d,%d,%d,%d,%d,%d],"iode":%d,"iodcrc":%d,"ura":%d,"refd":%d,"vendor":%d`,
		s.IOD[0], s.IOD[1], s.IOD[2], s.IOD[3], s.IOD[4], s.IOD[5], s.IODE, s.IODCRC, s.URA, refd, s.Vendor)
	d.reals("deph", s.Orbit[:]...)
	d.reals("ddeph", s.OrbitRate[:]...)
	d.reals("dclk", s.Clock[:]...)
	d.reals("hrclk", s.HighRateClock)
	d.WriteString(`,"bias":[`)
	sep := ""
	bit := map[bool]int{true: 1}
	for c := gnss.Code(1); c <= gnss.MaxCode; c++ {
		b := &s.Bias[c]
		if !b.HasCode && !b.HasPhase {
			continue
		}
		fmt.Fprintf(d, `%s{"code":"%s","vc":%d,"vp":%d,"cb":"%s","pb":"%s","std":"%s","disc":%d}`, sep, c,
			bit[b.HasCode], bit[b.HasPhase], hex(float64(b.Code)), hex(b.Phase), hex(float64(b.PhaseStd)), b.Discontinuity)
		sep = ","
	}
	d.WriteString("]}\n")
}

// Region は広域電離層補正を書く。
func (d *Dump) Region(r *navstore.Region) {
	bit := map[bool]int{true: 1}
	fmt.Fprintf(d, `{"type":"region","rid":%d,"alert":%d,"narea":%d}`+"\n", r.ID, bit[r.Alert], r.NumAreas)
	for i, a := range r.Areas {
		if a == nil || !a.Valid {
			continue
		}
		fmt.Fprintf(d, `{"type":"area","rid":%d,"area":%d,"sid":%d,"stec":%d`, r.ID, i, bit[a.Circle], a.Type)
		d.reals("ref", a.Ref[:]...)
		d.reals("span", a.Span[:]...)
		d.WriteString("}\n")
		for _, s := range a.Sats {
			fmt.Fprintf(d, `{"type":"stec","rid":%d,"area":%d,"sat":"%s","sqi":%d`, r.ID, i, s.Sat, s.SQI)
			d.time("t0", s.Time)
			d.reals("coef", s.Coef[:]...)
			d.WriteString("}\n")
		}
	}
}

// Return は、観測、暦、補正以外の解読器の戻り値を書く。
func (d *Dump) Return(v int) { fmt.Fprintf(d, `{"type":"ret","ret":%d}`+"\n", v) }
