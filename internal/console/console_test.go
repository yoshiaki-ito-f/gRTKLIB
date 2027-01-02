package console

import (
	"bytes"
	"context"
	"fmt"
	"io"
	"math"
	"net"
	"os"
	"path/filepath"
	"regexp"
	"strings"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/binex/binextest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/eventlog"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/rtserver"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

type recordClock struct{ t gtime.Time }

func (c *recordClock) GPST() gtime.Time { return c.t }
func (c *recordClock) Tick() int64      { return int64(math.Round(c.t.Sub(enginetest.T0) * 1000)) }

// record は、GPS の放送暦と3秒間の観測を記録したファイルを作る。
func record(t *testing.T, path string) {
	t.Helper()
	nav := enginetest.Constellation()
	c := &recordClock{enginetest.T0.Add(600)}
	s, err := stream.Open(config.StreamFile, path+"::T", stream.Write, stream.Options{Clock: c})
	if err != nil {
		t.Fatal(err)
	}
	defer s.Close()
	var b []byte
	for i := range nav.Eph {
		if e := &nav.Eph[i]; e.Sat.System() == gnss.GPS {
			b = append(b, binextest.GPS(e)...)
		}
	}
	for range 3 {
		var obs []gnss.Observation
		for _, o := range enginetest.Observe(nav, coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}.ECEF(), [3]float64{}, c.t, 1000, 0) {
			if o.Sat.System() == gnss.GPS {
				obs = append(obs, o)
			}
		}
		if err := s.Write(append(b, binextest.Observations(c.t, obs)...)); err != nil {
			t.Fatal(err)
		}
		b, c.t = nil, c.t.Add(1)
	}
}

// user は、端末を使う人の代わり。
type user struct {
	t    *testing.T
	c    io.ReadWriter
	seen []byte
}

// expect は、want が届くまで読み、そこまでの内容を返す。
func (u *user) expect(want string) string {
	u.t.Helper()
	buf := make([]byte, 4096)
	end := time.Now().Add(20 * time.Second)
	for {
		if i := bytes.Index(u.seen, []byte(want)); i >= 0 {
			s := string(u.seen[:i+len(want)])
			u.seen = u.seen[i+len(want):]
			return s
		}
		if d, ok := u.c.(interface{ SetReadDeadline(time.Time) error }); ok {
			_ = d.SetReadDeadline(end)
		}
		n, err := u.c.Read(buf)
		if u.seen = append(u.seen, buf[:n]...); err != nil && n == 0 {
			u.t.Fatalf("%q が届きません: %v\n%q", want, err, u.seen)
		}
	}
}

func (u *user) send(s string) {
	u.t.Helper()
	if _, err := io.WriteString(u.c, s); err != nil {
		u.t.Fatal(err)
	}
}

// do は、命令を送って、次の入力待ちまでの出力を返す。
func (u *user) do(cmd string) string {
	u.t.Helper()
	u.send(cmd + "\r\n")
	return u.expect("rtkrcv> ")
}

func newApp(t *testing.T, text string) (*App, string) {
	t.Helper()
	dir := t.TempDir()
	record(t, dir+"/r.bnx")
	path := dir + "/run.conf"
	text = "pos1-posmode=single\npos1-navsys=1\npos1-tropopt=saas\npos1-ionoopt=off\npos1-frequency=l1\npos2-ign_chierr=on\n" +
		"inpstr1-type=file\ninpstr1-format=binex\ninpstr1-path=" + dir + "/r.bnx::T\noutstr1-type=file\noutstr1-path=" + dir + "/out.pos\n" + text
	if err := os.WriteFile(path, []byte(text), 0o600); err != nil {
		t.Fatal(err)
	}
	c, w, err := config.Load(path, config.Rtkrcv)
	if err != nil || len(w) > 0 {
		t.Fatal(w, err)
	}
	a := NewApp("rtkrcv", path, c, rtserver.Options{Virtual: true, Keep: rtserver.NewKeep(), Log: eventlog.New(nil, 0)})
	t.Cleanup(func() { _, _ = a.Stop() })
	return a, dir
}

// telnet は、App を動かして、つなぐ関数と、終わりを待つ関数を返す。
func telnet(t *testing.T, a *App) (dial func() *user, wait func()) {
	t.Helper()
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(t.Context())
	done := make(chan error, 1)
	go func() { done <- a.Run(ctx, l, "") }()
	t.Cleanup(cancel)
	dial = func() *user {
		c, err := net.Dial("tcp", l.Addr().String())
		if err != nil {
			t.Fatal(err)
		}
		t.Cleanup(func() { c.Close() })
		return &user{t: t, c: c}
	}
	return dial, func() {
		t.Helper()
		select {
		case err := <-done:
			if err != nil {
				t.Error(err)
			}
		case <-time.After(20 * time.Second):
			t.Fatal("終わりません")
		}
	}
}

func contains(t *testing.T, name, got string, want ...string) {
	t.Helper()
	for _, w := range want {
		if !regexp.MustCompile(w).MatchString(got) {
			t.Errorf("%s に %q がありません\n%s", name, w, got)
		}
	}
}

func TestCommands(t *testing.T) {
	a, dir := newApp(t, "console-passwd=secret\n")
	dial, wait := telnet(t, a)
	u := dial()
	u.expect("password: ")
	u.send("wrong\r\n")
	contains(t, "パスワード", u.expect("password: "), `\*{5}`, "invalid password")
	u.send("secret\r\n")
	u.expect("rtkrcv> ")

	contains(t, "stop", u.do("stop"), "positioning is not running")
	contains(t, "status", u.do("status"), `rtk server state +: stop`, `solution status +: -`)
	for _, c := range []string{"solution", "satellite", "observ", "navidata", "ssr", "stream", ""} {
		u.do(c) // 測位の前でも使える
	}
	contains(t, "start", u.do("start"), "positioning started")
	<-a.Done()
	contains(t, "status", u.do("status"), `# of processed epochs +: 3\r`, `solution status +: single`, `input1 data +: obs\(3\),nav\(24\)`,
		`pos llh \(deg,m\) rover +: 38\.2[45]\d*,140\.8`, `positioning mode +: single`)
	contains(t, "solution", u.do("solution"), `(SINGLE\) N:38 (14|15) .*\r\n.*){3}`)
	contains(t, "satellite", u.do("sat"), `SAT C1 +Az +El L1 L2`, `G\d\d OK`)
	contains(t, "satellite", u.do("satellite -6"), ` L6`)
	contains(t, "observ", u.do("observ -1"), `G\d\d 1 1C`)
	if s := u.do("observ -E"); strings.Contains(s, "G01") {
		t.Errorf("衛星系を絞れません: %s", s)
	}
	contains(t, "navidata", u.do("nav"), `G01  OK`, `LEAPS: \d+`)
	contains(t, "ssr", u.do("ssr"), `SAT +S UDI`)
	contains(t, "stream", u.do("stream"), `input1 +file +binex`, `output1 +file +llh`, `log1 +- `, `monitor +- `)

	// 始め直すと出力を上書きするので、確かめる。
	u.send("restart\r\n")
	u.expect("out.pos? (y/n): ")
	contains(t, "restart", u.do("n"), `n\r\n`)
	if _, running, _ := a.state(); running {
		t.Error("断ったのに始めました")
	}

	contains(t, "set", u.do("set elmask 20"), "option pos1-elmask changed")
	contains(t, "set", u.do("set pos1-elmask abc"), "invalid value")
	contains(t, "set", u.do("set nothing 1"), "unknown option")
	u.send("set pos1-posmode\r\n")
	u.expect("pos1-posmode: ")
	contains(t, "set", u.do("dgps"), "option pos1-posmode changed")
	contains(t, "option", u.do("option pos1-"), `\*pos1-elmask +=20`, `\*pos1-posmode +=dgps`, ` pos1-navsys +=1`)
	u.send("start\r\n")
	u.expect("(y/n): ")
	contains(t, "start", u.do("y"), "needs a base station input", "cannot start positioning")
	contains(t, "save", u.do("save "+dir+"/saved.conf"), "options saved")
	if st, err := os.Stat(dir + "/saved.conf"); err != nil || st.Mode().Perm() != 0o600 {
		t.Error(st, err)
	}
	contains(t, "load", u.do("load"), "options loaded")
	contains(t, "option", u.do("option pos1-posmode"), `=single`)
	contains(t, "load", u.do("load "+dir+"/saved.conf"), "options loaded")
	contains(t, "option", u.do("option pos1-posmode"), `=dgps`)
	contains(t, "load", u.do("load "+dir+"/none"), "cannot load options")

	contains(t, "log", u.do("log "+dir+"/log"), "log started")
	contains(t, "help", u.do("?"), "satellite")
	contains(t, "help", u.do("help path"), "ntripcli")
	u.do("log off")
	if b, _ := os.ReadFile(dir + "/log"); !strings.Contains(string(b), "ntripcli") {
		t.Errorf("端末の記録がありません: %q", b)
	}
	contains(t, "!", u.do("!echo a$((1+1))b; exit 3"), "a2b\r\n", "exit status 3")
	contains(t, "?", u.do("xyz"), "unknown command: xyz")
	contains(t, "shutdown", u.do("shut"), "type the full word shutdown")

	// 繰り返しの表示は、Ctrl-C か telnet の中断で止まる。
	for _, stop := range []string{"\x03", "\xff\xf4"} {
		for _, cmd := range []string{"status 0.02", "solution 0.02", "error", "!sleep 60"} {
			u.send(cmd + "\r\n")
			u.expect(cmd + "\r\n")
			if cmd == "status 0.02" {
				u.expect("monitor port")
				u.expect("monitor port")
			}
			u.send(stop)
			u.expect("rtkrcv> ")
		}
	}

	v := dial() // 2つ目の端末
	v.expect("password: ")
	v.send("secret\r\n")
	v.expect("rtkrcv> ")
	v.send("exit\r\n")
	if b, err := io.ReadAll(v.c); err != nil {
		t.Errorf("%q %v", b, err)
	}
	u.send("shutdown\r\n")
	wait()
}

// パスワードが無いか既定値のままの telnet では、シェルを使わせない。
func TestShellRefused(t *testing.T) {
	for _, password := range []string{"", config.Default().Server.Password} {
		a, _ := newApp(t, "console-passwd="+password+"\n")
		dial, _ := telnet(t, a)
		u := dial()
		if password != "" {
			u.expect("password: ")
			u.send(password + "\r\n")
		}
		u.expect("rtkrcv> ")
		contains(t, "!", u.do("!echo a$((1+1))b"), "shell commands are not allowed")
		u.send("\x04") // 空の行での Ctrl-D
		if _, err := io.ReadAll(u.c); err != nil {
			t.Error(err)
		}
	}
}

// 止まらない相手でも、読まない相手でも、shutdown で終わる。
func TestCancel(t *testing.T) {
	a, _ := newApp(t, "")
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(t.Context())
	done := make(chan error, 1)
	go func() { done <- a.Run(ctx, l, "") }()
	c, err := net.Dial("tcp", l.Addr().String())
	if err != nil {
		t.Fatal(err)
	}
	defer c.Close()
	fmt.Fprint(c, "status 0.001\r\n")
	time.Sleep(50 * time.Millisecond)
	cancel()
	select {
	case <-done:
	case <-time.After(5 * time.Second):
		t.Fatal("終わりません")
	}
}

// loop は、書いたものをためる端末。
type loop struct{ bytes.Buffer }

func (l *loop) Read([]byte) (int, error) { return 0, io.EOF }
func (l *loop) Close() error             { return nil }

func typed(t *terminal, s string) string {
	t.line, t.cur, t.at, t.brk = t.line[:0], 0, 0, false
	for _, c := range []byte(s) {
		t.key(c)
	}
	return string(t.line)
}

func TestEdit(t *testing.T) {
	x := newTerminal(&loop{}, true)
	x.history = []string{"two", "one"}
	for _, c := range []struct{ in, want string }{
		{"abc", "abc"},
		{"abc\x1b[D\x1b[DX", "aXbc"},
		{"abc\x1b[D\x7fY\x1b[CZ", "aYcZ"},
		{"ab\x08\x08\x08c", "c"},
		{"x\x1b[A", "two"},
		{"\x1b[A\x1b[A\x1b[A", "one"},
		{"\x1b[A\x1b[A\x1b[B", "two"},
		{"\x1b[A\x1b[B\x1b[Bz", "z"},
		{"a\xff\xfd\x03b", "ab"},               // DO SGA
		{"a\xff\xfa\x18\x00vt\xff\xf0b", "ab"}, // SB ... SE
		{"ab\xff\xf7c", "ac"},                  // EC
		{"ab\xff\xf8c", "c"},                   // EL
		{"観測", "観測"},
	} {
		if got := typed(x, c.in); got != c.want {
			t.Errorf("%q: %q、正しくは %q", c.in, got, c.want)
		}
	}
	if typed(x, strings.Repeat("a", maxLine+9)); len(x.line) != maxLine {
		t.Error(len(x.line))
	}
	x.blind = true
	x.rw.(*loop).Reset()
	typed(x, "pw\x1b[D!")
	if s := x.rw.(*loop).String(); strings.ContainsAny(s, "pw!") {
		t.Errorf("パスワードが見えています: %q", s)
	}
}

func FuzzTerminal(f *testing.F) {
	f.Add([]byte("abc\x1b[D\x7f\xff\xfd\x03\xff\xfa\x18\xff\xf0\x1b[A\x03\r\n"))
	f.Fuzz(func(t *testing.T, b []byte) {
		x := newTerminal(&loop{}, true)
		x.history = []string{"two", "one"}
		for _, c := range b {
			if x.key(c); x.cur < 0 || x.cur > len(x.line) {
				t.Fatal(x.cur, len(x.line))
			}
		}
	})
}

func TestHidePassword(t *testing.T) {
	for in, want := range map[string]string{
		"user:p@ss@host:2101/MNT": "user:***@host:2101/MNT", ":pw@host/MNT": ":***@host/MNT", "user@host/MNT": "user@host/MNT", "/a/b": "/a/b",
	} {
		if got := stream.HidePassword(in); got != want {
			t.Errorf("%s: %s", in, got)
		}
	}
}

func TestMonitor(t *testing.T) {
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	port := l.Addr().(*net.TCPAddr).Port
	l.Close()
	s, stop, err := OpenMonitor(port)
	if err != nil {
		t.Fatal(err)
	}
	c, err := net.Dial("tcp", fmt.Sprintf("127.0.0.1:%d", port))
	if err != nil {
		t.Fatal(err)
	}
	defer c.Close()
	u := &user{t: t, c: c}
	u.expect("\r")
	if err := s.Write([]byte("solution\r\n")); err != nil {
		t.Fatal(err)
	}
	u.expect("solution\r\n")
	go stop()
	u.expect(monitorFarewell)
}

func TestSolutionFormats(t *testing.T) {
	c := config.Default()
	p := coord.Geodetic{Lat: -35.5 * coord.Deg, Lon: -149.25 * coord.Deg, H: 100}
	x := &rtserver.Located{Base: p.ECEF()}
	x.Pos = p.ECEF()
	for i, e := range [3]coord.ECEF{{1}, {0, 1}, {0, 0, 1}} { // 東へ3 m、北へ4 m
		v := p.ToENU(e)
		x.Pos[i] += 3*v[0] + 4*v[1]
	}
	x.Time, x.Status, x.NumSat, x.Ratio, x.Age = gtime.Date(2026, 8, 5, 1, 2, 3.5), 1, 9, 12.5, 1
	c.Server.ConsoleFlags = 2
	for i, want := range []string{" S:35 29 59.8702 W:149 14 59.8810 H: 100.000", " S:35.4999", ` X:`, " E:       3.000 N:       4.000 U:", " P:      -0.000 Y:      36.870 L:       5.000"} {
		c.Server.ConsoleFormat = i
		var b bytes.Buffer
		appendSolution(&b, c, x)
		if s := b.String(); !strings.HasPrefix(s, "2026/08/05 01:02:03.5 (FIX   )"+want) || !strings.HasSuffix(s, " A: 1.0 R: 12.5 N: 9\n") {
			t.Errorf("%d: %q", i, s)
		}
	}
	for i, want := range []string{"2026/08/05 01:02:03.5", "2026/08/05 01:01:45.50", "2026/08/05 10:01:45.50", "  2430 262923.50"} {
		if got := timeText(i, x.Time); got != want {
			t.Errorf("%d: %q", i, got)
		}
	}
}

func TestSaveKeepsSettings(t *testing.T) {
	a, dir := newApp(t, "")
	a.cfg.Server.Password = "p"
	path := filepath.Join(dir, "x.conf")
	if err := a.save(path); err != nil {
		t.Fatal(err)
	}
	c, w, err := config.Load(path, config.Rtkrcv)
	if err != nil || len(w) > 0 {
		t.Fatal(w, err)
	}
	if c.Server != a.cfg.Server {
		t.Errorf("%+v\n%+v", c.Server, a.cfg.Server)
	}
}
