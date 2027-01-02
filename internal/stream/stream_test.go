package stream

import (
	"bytes"
	"context"
	"encoding/binary"
	"fmt"
	"io"
	"net"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

var day = gtime.Date(2026, 8, 5, 0, 0, 0)

// fakeClock は、試験で進める時計。
type fakeClock struct{ ms int64 }

func (c *fakeClock) GPST() gtime.Time { return day.Add(float64(c.ms) * 0.001) }
func (c *fakeClock) Tick() int64      { return 5000 + c.ms }

func options() Options {
	return Options{Clock: new(fakeClock), Timeout: 5 * time.Second, Reconnect: time.Second}
}

func open(t *testing.T, kind config.StreamType, path string, mode Mode, o Options) *Stream {
	t.Helper()
	s, err := Open(kind, path, mode, o)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { s.Close() })
	return s
}

// port は、空いているポートの番号を返す。
func freePort(t *testing.T) string {
	t.Helper()
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	_, p, _ := net.SplitHostPort(l.Addr().String())
	return p
}

// eventually は、f が成り立つまで待つ。
func eventually(t *testing.T, what string, f func() bool) {
	t.Helper()
	for end := time.Now().Add(10 * time.Second); time.Now().Before(end); time.Sleep(5 * time.Millisecond) {
		if f() {
			return
		}
	}
	t.Fatalf("待っても成り立ちません: %s", what)
}

// expect は、合わせて want になるまで読む。
func expect(t *testing.T, s *Stream, want string) {
	t.Helper()
	var got []byte
	done := make(chan error, 1)
	go func() {
		for len(got) < len(want) {
			c, err := s.Read()
			if err != nil {
				done <- err
				return
			}
			got = append(got, c.Data...)
		}
		done <- nil
	}()
	select {
	case err := <-done:
		if err != nil || string(got) != want {
			t.Fatalf("%q、正しくは %q: %v", got, want, err)
		}
	case <-time.After(10 * time.Second):
		t.Fatalf("%q が届きません", want)
	}
}

func TestPaths(t *testing.T) {
	for in, want := range map[string]address{
		"u:p@h:2101/M1:text":  {"u", "p", "h", "2101", "M1", "text"},
		"u@x:p@d@h/M":         {"u@x", "p@d", "h", "", "M", ""},
		":5000":               {"", "", "", "5000", "", ""},
		"[::1]:80/M":          {"", "", "::1", "80", "M", ""},
		"192.168.0.1:2101":    {"", "", "192.168.0.1", "2101", "", ""},
		":pw@:2101/RTCM:1;2;": {"", "pw", "", "2101", "RTCM", "1;2;"},
	} {
		if got := parseAddress(in); got != want {
			t.Errorf("%s: %+v", in, got)
		}
	}
	f, err := parseFilePath("/a/b.ubx::T::+1.5::x10::S=24::P=8")
	if want := (filePath{"/a/b.ubx", true, 1.5, 10, 24, 8}); err != nil || f != want {
		t.Errorf("%+v %v", f, err)
	}
	for _, in := range []string{"a::x0", "a::Q", "a::+b", "a::", "a::P=3", "a::x-1"} {
		if _, err := parseFilePath(in); err == nil {
			t.Errorf("%s の誤りを見逃しています", in)
		}
	}
	p, err := parseSerialPath("ttyUSB0:115200:7:e:2:rts#3000")
	if want := (serialPath{"/dev/ttyUSB0", 115200, 7, 'E', 2, true, "3000"}); err != nil || p != want {
		t.Errorf("%+v %v", p, err)
	}
	for _, in := range []string{"", "a:12345", "a:9600:9", "a:9600:8:x", "a:9600:8:n:3", "a:9600:8:n:1:dtr", "a#x"} {
		if _, err := parseSerialPath(in); err == nil {
			t.Errorf("%q の誤りを見逃しています", in)
		}
	}
}

func TestFile(t *testing.T) {
	dir := t.TempDir()
	o := options()
	clock := o.Clock.(*fakeClock)
	// 2つのファイルに、時刻をずらして書く。
	a := open(t, config.StreamFile, dir+"/%Y/a.bin::T", Write, o)
	clock.ms = 100
	b := open(t, config.StreamFile, dir+"/b.bin::T::P=8", Write, o)
	for _, x := range []struct {
		ms int64
		s  *Stream
		d  string
	}{{200, a, "a1"}, {250, b, "b1"}, {300, a, "a2"}, {300, b, "b2"}, {1400, a, "a3"}} {
		clock.ms = x.ms
		if err := x.s.Write([]byte(x.d)); err != nil {
			t.Fatal(err)
		}
	}
	a.Close()
	b.Close()
	if err := a.Write([]byte("x")); err == nil {
		t.Error("閉じたファイルに書けています")
	}

	ra := open(t, config.StreamFile, dir+"/2026/a.bin::T::x10", Read, o)
	rb := open(t, config.StreamFile, dir+"/b.bin::T::P=8", Read, o)
	Sync([]*Stream{nil, ra, rb})
	if first, last, ok := rb.Recorded(); !ok || first.Format(3) != "2026/08/05 00:00:00.100" || last.Format(3) != "2026/08/05 00:00:00.300" {
		t.Errorf("%v %v %v", first, last, ok)
	}
	var got []string
	for _, s := range []*Stream{ra, rb} {
		for {
			c, err := s.Next()
			if err == io.EOF {
				break
			} else if err != nil {
				t.Fatal(err)
			}
			if d := c.Time.Sub(day)*1000 - float64(c.Tick); d > 0.01 || d < -0.01 {
				t.Errorf("時刻 %v、%d ms", c.Time, c.Tick)
			}
			got = append(got, fmt.Sprintf("%s@%d", c.Data, c.Tick))
		}
	}
	if s := strings.Join(got, " "); s != "a1@200 a2@300 a3@1400 b1@250 b2@300" {
		t.Error(s)
	}
	if st := ra.Status(); st.In != 6 || st.Message != "end" || st.State != Active {
		t.Errorf("%+v", st)
	}

	// 10倍の速さで、記録した間隔を保って読む。途中から始めると、前のデータはまとめて届く。
	rc := open(t, config.StreamFile, dir+"/2026/a.bin::T::x10::+0.3", Read, o)
	if s, ok := rc.StartTime(); !ok || s.Sub(day) != 0.3 {
		t.Errorf("%v %v", s, ok)
	}
	begin := time.Now()
	expect(t, rc, "a1a2")
	early := time.Since(begin)
	expect(t, rc, "a3")
	if d := time.Since(begin); early > 90*time.Millisecond || d < 105*time.Millisecond {
		t.Errorf("%v と %v で読めました", early, d)
	}

	// 時刻タグなしで書き直すと、古いタグは消える。
	open(t, config.StreamFile, dir+"/b.bin", Write, o).Close()
	if _, err := os.Stat(dir + "/b.bin.tag"); !os.IsNotExist(err) {
		t.Error("古い時刻タグが残っています", err)
	}
	for _, p := range []string{dir, dir + "/none", dir + "/b.bin::T"} {
		if _, err := Open(config.StreamFile, p, Read, o); err == nil {
			t.Errorf("%s を開けています", p)
		}
	}
}

// 違う計算機で記録したファイルは、見出しの時刻で合わせる。
func TestSyncByTime(t *testing.T) {
	dir := t.TempDir()
	make := func(name string, tick uint32, at gtime.Time) {
		h := append([]byte("TIMETAG"), bytes.Repeat([]byte{0}, tagText-7)...)
		h = binary.LittleEndian.AppendUint32(h, tick)
		h = binary.LittleEndian.AppendUint32(h, uint32(at.Sec))
		h = binary.LittleEndian.AppendUint64(h, 0)
		h = binary.LittleEndian.AppendUint32(h, 50)
		h = binary.LittleEndian.AppendUint32(h, 1)
		for n, b := range map[string][]byte{name: {1}, name + ".tag": h} {
			if err := os.WriteFile(filepath.Join(dir, n), b, 0o666); err != nil {
				t.Fatal(err)
			}
		}
	}
	make("a", 4e9, day)
	make("b", 1000, day.Add(2))
	make("c", 4e9-1000, day)
	var list []*Stream
	for _, n := range []string{"a", "b", "c"} {
		list = append(list, open(t, config.StreamFile, dir+"/"+n+"::T", Read, options()))
	}
	Sync(list)
	for i, want := range []int64{50, 2050, 0} { // 始まりより前のデータは、始まりに届く
		if c, err := list[i].Next(); err != nil || c.Tick != want {
			t.Errorf("%d: %+v %v", i, c, err)
		}
	}
}

func TestSwap(t *testing.T) {
	dir := t.TempDir()
	o := options()
	o.SwapMargin = 10
	clock := o.Clock.(*fakeClock)
	s := open(t, config.StreamFile, dir+"/%h.txt::S=1", Write, o)
	for _, m := range []struct {
		sec  int64
		data string
	}{{3000, "a"}, {3595, "b"}, {3605, "c"}, {3615, "d"}} { // 切り替えの前後10秒は両方に書く
		clock.ms = m.sec * 1000
		if err := s.Write([]byte(m.data)); err != nil {
			t.Fatal(err)
		}
	}
	for n, want := range map[string]string{"00.txt": "abc", "01.txt": "bcd"} {
		if b, err := os.ReadFile(filepath.Join(dir, n)); err != nil || string(b) != want {
			t.Errorf("%s: %q %v", n, b, err)
		}
	}
}

func TestTCP(t *testing.T) {
	p := freePort(t)
	o := options()
	c := open(t, config.StreamTCPCli, "127.0.0.1:"+p, Read, o) // 相手より先に始める
	eventually(t, "接続の失敗", func() bool { s := c.Status(); return s.State == Closed && strings.Contains(s.Message, "error") })
	if err := c.Write([]byte("x")); err != errNotConnected {
		t.Error(err)
	}
	for _, text := range []string{"hello", "again"} { // 2回目は、切れた後につなぎ直したもの
		s, err := Open(config.StreamTCPSvr, ":"+p, Read, o)
		if err != nil {
			t.Fatal(err)
		}
		if _, err := Open(config.StreamTCPSvr, ":"+p, Read, o); err == nil {
			t.Error("同じポートを2回開けています")
		}
		if s.Status().State != Waiting {
			t.Errorf("%+v", s.Status())
		}
		eventually(t, "接続", func() bool { return s.Status().State >= Connected && c.Status().State >= Connected })
		if err := s.Write([]byte(text)); err != nil {
			t.Fatal(err)
		}
		expect(t, c, text)
		if err := c.SendCommand(context.Background(), "# 注釈\nLOG\n!WAIT 1\n!HEX 0d a\n"); err != nil {
			t.Fatal(err)
		}
		expect(t, s, "LOG\r\n\r\n")
		if a, b := s.Status(), c.Status(); a.State != Active || a.Message != "127.0.0.1" || a.Out != 5 || b.In < 5 {
			t.Errorf("%+v %+v", a, b)
		}
		s.Close()
		if _, err := s.Read(); err != io.EOF {
			t.Error(err)
		}
		eventually(t, "切断", func() bool { return c.Status().State < Connected })
	}
	if err := c.SendCommand(context.Background(), "!UBX CFG"); err == nil {
		t.Error("対応していない命令を受け付けています")
	}
	for _, path := range []string{"", "host", "host:x", ":70000"} {
		if _, err := Open(config.StreamTCPCli, path, Read, o); err == nil {
			t.Errorf("%q を開けています", path)
		}
	}
}

// 受信が途絶えたら、切れたとみなしてつなぎ直す。
func TestTimeout(t *testing.T) {
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	conns := make(chan net.Conn, 4)
	go func() {
		for {
			c, err := l.Accept()
			if err != nil {
				return
			}
			conns <- c
		}
	}()
	o := options()
	o.Timeout = time.Second
	c := open(t, config.StreamTCPCli, l.Addr().String(), Read, o)
	first := <-conns
	defer first.Close()
	eventually(t, "時間切れ", func() bool { return c.Status().Message == "timeout" })
	second := <-conns
	defer second.Close()
	if _, err := second.Write([]byte("ok")); err != nil {
		t.Fatal(err)
	}
	expect(t, c, "ok")
}

func TestNTRIP(t *testing.T) {
	p := freePort(t)
	o := options()
	cas := open(t, config.StreamNTRIPCas, "u:pw@:"+p+"/RTCM:text", Write, o)
	cli := open(t, config.StreamNTRIPCli, "u:pw@127.0.0.1:"+p+"/RTCM", Read, o)
	eventually(t, "接続", func() bool { return cas.Status().State == Connected && cli.Status().State == Connected })
	if err := cas.Write([]byte("data")); err != nil {
		t.Fatal(err)
	}
	expect(t, cli, "data")
	if m := cli.Status().Message; m != "127.0.0.1/RTCM" {
		t.Error(m)
	}
	for path, want := range map[string]string{"u:bad@127.0.0.1:" + p + "/RTCM": "HTTP/1.0 401 Unauthorized", "127.0.0.1:" + p + "/NONE": "no mountp"} {
		x := open(t, config.StreamNTRIPCli, path, Read, o)
		eventually(t, want, func() bool { return strings.Contains(x.Status().Message, want) })
	}
	ask := func(request string) string {
		c, err := net.Dial("tcp", "127.0.0.1:"+p)
		if err != nil {
			t.Fatal(err)
		}
		defer c.Close()
		fmt.Fprint(c, request)
		_ = c.SetReadDeadline(time.Now().Add(300 * time.Millisecond))
		b, _ := io.ReadAll(c)
		return string(b)
	}
	const v2 = " HTTP/1.1\r\nUser-Agent: NTRIP x\r\nNtrip-Version: Ntrip/2.0\r\n"
	for request, want := range map[string]string{
		"GET /" + v2 + "\r\n":      "STR;RTCM;text\r\nENDSOURCETABLE",
		"GET /A" + v2 + "\r\n":     "404 Not Found",
		"GET /RTCM" + v2 + "\r\n":  "401 Unauthorized",
		"POST /RTCM" + v2 + "\r\n": "",
		"GET /RTCM" + v2 + "Authorization: " + basicAuth("u", "pw") + "\r\n\r\n": "200 OK",
		"GET /RTCM HTTP/1.0\r\n\r\n": "", // User-Agent なし
	} {
		if got := ask(request); !strings.Contains(got, want) || want == "" && got != "" {
			t.Errorf("%q: %q", request, got)
		}
	}

	// 中継を通した要求と、データを送る側の要求。
	serve := func(response string) (addr string, got chan string) {
		l, err := net.Listen("tcp", "127.0.0.1:0")
		if err != nil {
			t.Fatal(err)
		}
		t.Cleanup(func() { l.Close() })
		got = make(chan string, 8)
		go func() {
			c, err := l.Accept()
			if err != nil {
				return
			}
			defer c.Close()
			buf := make([]byte, 4096)
			n, _ := c.Read(buf)
			got <- string(buf[:n])
			fmt.Fprint(c, response)
			n, _ = c.Read(buf)
			got <- string(buf[:n])
		}()
		return l.Addr().String(), got
	}
	o.Proxy = ""
	addr, got := serve("ICY 200 OK\r\nfirst")
	o.Proxy = addr
	x := open(t, config.StreamNTRIPCli, "caster.example/M", Read, o)
	expect(t, x, "first")
	if r := <-got; !strings.HasPrefix(r, "GET http://caster.example:2101/M HTTP/1.0\r\nUser-Agent: NTRIP ") || !strings.HasSuffix(r, "Connection: close\r\n\r\n") {
		t.Errorf("%q", r)
	}
	o.Proxy = ""
	addr, got = serve("OK\r\n")
	w := open(t, config.StreamNTRIPSvr, ":pw@"+addr+"/M:str", Write, o)
	eventually(t, "送る側の接続", func() bool { return w.Write([]byte("rtcm")) == nil })
	if r := <-got; !strings.HasPrefix(r, "SOURCE pw M\r\n") || !strings.Contains(r, "\r\nSTR: str\r\n\r\n") {
		t.Errorf("%q", r)
	}
	if r := <-got; r != "rtcm" {
		t.Errorf("%q", r)
	}
	for _, path := range []string{"host", "/M", "h:x/M", "h/M\r\nX"} {
		if _, err := Open(config.StreamNTRIPCli, path, Read, o); err == nil {
			t.Errorf("%q を開けています", path)
		}
	}
}

// 遅い相手がいても、書く側は待たされない。
func TestSlowClient(t *testing.T) {
	p := freePort(t)
	s := open(t, config.StreamTCPSvr, ":"+p, Write, options())
	c, err := net.Dial("tcp", "127.0.0.1:"+p)
	if err != nil {
		t.Fatal(err)
	}
	defer c.Close()
	eventually(t, "接続", func() bool { return s.Status().State == Connected })
	b := make([]byte, 1<<20)
	begin := time.Now()
	for range 2 * queueSize {
		_ = s.Write(b)
	}
	if d := time.Since(begin); d > 5*time.Second {
		t.Errorf("書くのに %v かかりました", d)
	}
	eventually(t, "遅い相手の切断", func() bool { return s.Status().State == Waiting })
}

func FuzzPaths(f *testing.F) {
	f.Add("u:p@h:1/M:t")
	f.Add("a::T::x1::S=1")
	f.Fuzz(func(_ *testing.T, s string) {
		parseAddress(s)
		_, _ = parseFilePath(s)
		_, _ = parseSerialPath(s)
	})
}
