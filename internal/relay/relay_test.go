package relay

import (
	"bytes"
	"io"
	"math/rand/v2"
	"net"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/command"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/convert"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/encode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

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

func eventually(t *testing.T, what string, f func() bool) {
	t.Helper()
	for end := time.Now().Add(10 * time.Second); time.Now().Before(end); time.Sleep(5 * time.Millisecond) {
		if f() {
			return
		}
	}
	t.Fatalf("待っても成り立ちません: %s", what)
}

func file(path string) Endpoint   { return Endpoint{Type: config.StreamFile, Path: path} }
func tcpsvr(port string) Endpoint { return Endpoint{Type: config.StreamTCPSvr, Path: ":" + port} }
func read(t *testing.T, p string) string {
	t.Helper()
	b, err := os.ReadFile(p)
	if err != nil {
		t.Fatal(err)
	}
	return string(b)
}

func begin(t *testing.T, o Options) *Server {
	t.Helper()
	var msg bytes.Buffer
	r := &auxdata.Report{W: &msg}
	if o.Stream.Reconnect == 0 {
		o.Stream.Timeout, o.Stream.Reconnect = 5*time.Second, time.Second
	}
	Check(&o, r)
	if r.Errors > 0 {
		t.Fatal(msg.String())
	}
	s, err := Start(o, r)
	if err != nil {
		t.Fatal(err, msg.String())
	}
	t.Cleanup(func() { _ = s.Stop() })
	return s
}

func dial(t *testing.T, port string) net.Conn {
	t.Helper()
	c, err := net.Dial("tcp", "127.0.0.1:"+port)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { c.Close() })
	_ = c.SetDeadline(time.Now().Add(10 * time.Second))
	return c
}

func expect(t *testing.T, r io.Reader, want string) {
	t.Helper()
	b := make([]byte, len(want))
	if n, err := io.ReadFull(r, b); err != nil || string(b) != want {
		t.Fatalf("%q、正しくは %q: %v", b[:n], want, err)
	}
}

// 大きなファイルが、遅い相手にも、ほかのファイルにも、欠けずに届く。
func TestVirtualFile(t *testing.T) {
	dir := t.TempDir()
	data := make([]byte, 20<<20)
	rng := rand.NewChaCha8([32]byte{1})
	_, _ = rng.Read(data)
	in := filepath.Join(dir, "in")
	if err := os.WriteFile(in, data, 0o666); err != nil {
		t.Fatal(err)
	}
	p := freePort(t)
	s := begin(t, Options{Input: file(in), Outputs: []Endpoint{file(dir + "/a"), tcpsvr(p), file(dir + "/b"), file(dir + "/c")}, Virtual: true})
	c := dial(t, p)
	time.Sleep(100 * time.Millisecond)
	got, err := io.ReadAll(c)
	if err != nil || !bytes.Equal(got, data) {
		t.Errorf("%d バイト届きました: %v", len(got), err)
	}
	<-s.Done()
	if err := s.Stop(); err != nil {
		t.Error(err)
	}
	for _, n := range []string{"a", "b", "c"} {
		if read(t, dir+"/"+n) != string(data) {
			t.Errorf("%s が入力と違います", n)
		}
	}
}

// 時刻タグのある記録を待たずに処理すると、時刻タグも同じものができる。
func TestVirtualTag(t *testing.T) {
	dir := t.TempDir()
	c := &clock{time: gtime.Date(2026, 8, 5, 0, 0, 0)}
	w, err := stream.Open(config.StreamFile, dir+"/in::T", stream.Write, stream.Options{Clock: c})
	if err != nil {
		t.Fatal(err)
	}
	for _, ms := range []int64{100, 2500, 9000} {
		c.set(gtime.Date(2026, 8, 5, 0, 0, 0).Add(float64(ms)/1000), ms)
		if err := w.Write([]byte("data")); err != nil {
			t.Fatal(err)
		}
	}
	w.Close()
	s := begin(t, Options{Input: file(dir + "/in::T"), Outputs: []Endpoint{file(dir + "/%Y%m%d::T")}, Virtual: true})
	<-s.Done()
	if err := s.Stop(); err != nil {
		t.Error(err)
	}
	if read(t, dir+"/20260805") != "datadatadata" || read(t, dir+"/20260805.tag") != read(t, dir+"/in.tag") {
		t.Errorf("%q\n%q", read(t, dir+"/20260805.tag"), read(t, dir+"/in.tag"))
	}
}

// 命令、GGA、逆方向の中継、記録。-virtual でなければ、止めるまで動く。
func TestDuplex(t *testing.T) {
	dir := t.TempDir()
	pi, po, pq := freePort(t), freePort(t), freePort(t)
	in, out, other := tcpsvr(pi), tcpsvr(po), tcpsvr(pq)
	in.Commands = command.File{Start: "START\n", Stop: "STOP\n", Periodic: []command.Periodic{{Text: "P", Period: 200}}}
	in.Log, out.Log, other.Log = dir+"/in", dir+"/out", dir+"/other"
	other.Commands.Start = "HELLO\n"
	s := begin(t, Options{Input: in, Outputs: []Endpoint{other, out}, NMEA: time.Millisecond, RelayBack: 2,
		Position: coord.Geodetic{Lat: 35 * coord.Deg, Lon: 139 * coord.Deg, H: 50}.ECEF()})
	o, q := dial(t, po), dial(t, pq)
	expect(t, q, "HELLO\r\n")
	src := dial(t, pi)
	var got bytes.Buffer
	eventually(t, "始めと定期の命令、GGA", func() bool {
		_, _ = io.CopyN(&got, src, 1)
		return strings.Contains(got.String(), ",0000*") && strings.Count(got.String(), "P\r\n") >= 2
	})
	text := got.String()
	if !strings.Contains(text, "START\r\n") || strings.Count(text, "START") != 1 || !strings.Contains(text, ",3500.0000000,N,13900.0000000,E,1,10,1.0,") {
		t.Errorf("%q", text)
	}
	if _, err := src.Write([]byte("obs")); err != nil {
		t.Fatal(err)
	}
	expect(t, o, "obs")
	expect(t, q, "obs")
	if _, err := q.Write([]byte("ignored")); err != nil {
		t.Fatal(err)
	}
	if _, err := o.Write([]byte("back!")); err != nil {
		t.Fatal(err)
	}
	eventually(t, "逆方向の中継", func() bool { _, _ = io.CopyN(&got, src, 1); return strings.HasSuffix(got.String(), "back!") })
	eventually(t, "記録", func() bool { return read(t, dir+"/other") == "ignored" })
	if st := s.Status(); st[0].In != 3 || st[1].Out != 10 || st[2].Out != 3 {
		t.Errorf("%+v", st)
	}
	if err := s.Stop(); err != nil {
		t.Error(err)
	}
	rest, _ := io.ReadAll(src)
	if !strings.HasSuffix(got.String()+string(rest), "STOP\r\n") || strings.Contains(got.String()+string(rest), "ignored") {
		t.Errorf("%q", rest)
	}
	if read(t, dir+"/in") != "obs" || read(t, dir+"/out") != "back!" {
		t.Errorf("%q %q", read(t, dir+"/in"), read(t, dir+"/out"))
	}
}

// 受け取らない相手がいても、ほかの出力は止まらず、捨てた量が分かる。入力は、切れてもつなぎ直す。
func TestSlowOutput(t *testing.T) {
	dir := t.TempDir()
	pi, po := freePort(t), freePort(t)
	s := begin(t, Options{Input: Endpoint{Type: config.StreamTCPCli, Path: "127.0.0.1:" + pi}, Outputs: []Endpoint{tcpsvr(po), file(dir + "/a")}})
	slow := dial(t, po)
	_ = slow
	total := 0
	block := bytes.Repeat([]byte("x"), 1<<20)
	for range 2 {
		l, err := net.Listen("tcp", "127.0.0.1:"+pi)
		if err != nil {
			t.Fatal(err)
		}
		src, err := l.Accept()
		if err != nil {
			t.Fatal(err)
		}
		for range 20 {
			n, err := src.Write(block)
			if total += n; err != nil {
				t.Fatal(err)
			}
		}
		eventually(t, "ほかの出力", func() bool { return s.Status()[2].Out == int64(total) })
		src.Close()
		l.Close()
		eventually(t, "切断", func() bool { return s.Status()[0].State < stream.Connected })
	}
	if d := s.Status()[1].Dropped; d == 0 {
		t.Error("捨てた量が分かりません")
	}
	if err := s.Stop(); err != nil || len(read(t, dir+"/a")) != total {
		t.Error(err)
	}
}

// 書けないファイルは、最後に誤りとして知らせる。
func TestWriteError(t *testing.T) {
	if _, err := os.Stat("/dev/full"); err != nil {
		t.Skip("/dev/full がありません")
	}
	in := filepath.Join(t.TempDir(), "in")
	if err := os.WriteFile(in, []byte("x"), 0o666); err != nil {
		t.Fatal(err)
	}
	s := begin(t, Options{Input: file(in), Outputs: []Endpoint{file("/dev/full")}, Virtual: true})
	<-s.Done()
	if err := s.Stop(); err == nil || !strings.Contains(err.Error(), "cannot write output1") {
		t.Error(err)
	}
}

func TestCheck(t *testing.T) {
	dir := t.TempDir()
	in := filepath.Join(dir, "in")
	if err := os.WriteFile(in, nil, 0o666); err != nil {
		t.Fatal(err)
	}
	if err := os.Symlink(in, dir+"/link"); err != nil {
		t.Fatal(err)
	}
	var b bytes.Buffer
	r := &auxdata.Report{W: &b}
	bad := file(dir + "/b")
	bad.Commands.Periodic = []command.Periodic{{Text: "!UBX CFG"}}
	bad.Log = "x"
	Check(&Options{Input: file(in + "::T"), Outputs: []Endpoint{file(dir + "/link"), file(dir + "/a"), file(dir + "/./a::S=1"), bad, {Type: config.StreamUDPSvr}},
		RelayBack: 6}, r)
	Check(&Options{Input: Endpoint{Type: config.StreamNTRIPCas}, Outputs: []Endpoint{file(""), file("")}, Virtual: true}, r)
	Check(&Options{Input: file(dir + "/none")}, r)
	Check(&Options{Input: file(dir)}, r)
	Check(&Options{Input: Endpoint{Type: config.StreamUDPCli}}, r)
	for _, want := range []string{"error: output1 uses the same file as input", "error: output3 uses the same file as output2", "error: output4 command file: unsupported command: !UBX",
		"warning: log of output4 is ignored", "error: output5: udpsvr is only for input", "error: no such output to relay back: 6",
		"error: ntrips and ntripc are only for output", "error: output2 uses the same file as output1", "error: -virtual needs a file input",
		"error: cannot open input file", "error: input is a directory", "error: udpcli is only for output"} {
		if !strings.Contains(b.String(), want) {
			t.Errorf("%q がありません", want)
		}
	}
	if r.Errors != 11 {
		t.Errorf("誤りは %d 件\n%s", r.Errors, b.String())
	}
}

// station は、1006 を1つ作る。
func station(id int) []byte {
	return rtcm3.New(id).AppendStation(nil, 1006, &gnss.Station{Pos: coord.ECEF{-3957234, 3310201, 3737911}})
}

// 変換する出力と、そのまま送る出力を混ぜられる。UDP では、1つのメッセージが1つの送信になる。
func TestConvert(t *testing.T) {
	dir := t.TempDir()
	tm := gtime.Date(2026, 8, 5, 0, 0, 0)
	e := rtcm3.New(7)
	in := station(7)
	for i := range 31 {
		o := gnss.Observation{Time: tm.Add(float64(i)), Sat: gnss.NewSat(gnss.GPS, 5)}
		o.Signal[0] = gnss.Signal{Code: gnss.ParseCode("1C"), Range: 2.2e7, Phase: 1.1e8, SNR: 40000}
		in = e.AppendObservations(in, 1077, o.Time, []gnss.Observation{o}, false)
	}
	if err := os.WriteFile(dir+"/in", in, 0o666); err != nil {
		t.Fatal(err)
	}
	if err := os.Chtimes(dir+"/in", time.Unix(tm.Sec, 0), time.Unix(tm.Sec, 0)); err != nil {
		t.Fatal(err)
	}
	u, err := net.ListenPacket("udp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer u.Close()
	list := []convert.Message{{Message: 1074}, {Message: 1005, Interval: 10}}
	a := file(dir + "/a")
	a.Convert = list
	s := begin(t, Options{Input: file(dir + "/in"), Outputs: []Endpoint{a, file(dir + "/b"), {Type: config.StreamUDPCli, Path: u.LocalAddr().String(), Convert: list}},
		Convert: convert.Options{Format: config.InputRTCM3}, Virtual: true})
	<-s.Done()
	if err := s.Stop(); err != nil {
		t.Error(err)
	}
	if read(t, dir+"/b") != string(in) {
		t.Error("unconverted output differs from the input")
	}
	got, counts := read(t, dir+"/a"), map[int]int{}
	_ = u.SetReadDeadline(time.Now().Add(5 * time.Second))
	buf := make([]byte, 2000)
	for b := got; len(b) > 0; {
		n := int(b[1]&3)<<8 | int(b[2]) + 6
		counts[int(b[3])<<4|int(b[4])>>4]++
		if k, _, err := u.ReadFrom(buf); err != nil || string(buf[:k]) != b[:n] {
			t.Fatalf("datagram of %d bytes is not one message of %d bytes: %v", k, n, err)
		}
		b = b[n:]
	}
	if counts[1074] != 31 || counts[1005] != 3 || len(counts) != 2 {
		t.Errorf("messages %v", counts)
	}
}

// 開けないときは、問題をまとめて表示し、パスワードを見せない。
func TestStartError(t *testing.T) {
	var b bytes.Buffer
	o := Options{Input: Endpoint{Type: config.StreamNTRIPCli, Path: "u:secret@host"}, Outputs: []Endpoint{file(t.TempDir() + "/a")}}
	if _, err := Start(o, &auxdata.Report{W: &b}); err != auxdata.ErrInput || strings.Contains(b.String(), "secret") || !strings.Contains(b.String(), "u:***@host") {
		t.Errorf("%v %s", err, b.String())
	}
	if _, err := os.Stat(o.Outputs[0].Path); err == nil {
		t.Error("始めないのに、出力のファイルを作っています")
	}
}
