package stream

import (
	"context"
	"io"
	"net"
	"os"
	"strings"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
)

func freeUDPPort(t *testing.T) string {
	t.Helper()
	c, err := net.ListenPacket("udp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer c.Close()
	_, p, _ := net.SplitHostPort(c.LocalAddr().String())
	return p
}

// 長いデータは分けて送り、受け取る側では順に届く。
func TestUDP(t *testing.T) {
	p := freeUDPPort(t)
	o := options()
	in := open(t, config.StreamUDPSvr, ":"+p, Read, o)
	out := open(t, config.StreamUDPCli, "127.0.0.1:"+p, ReadWrite, o)
	long := strings.Repeat("0123456789", 300)
	if err := out.Write([]byte(long)); err != nil {
		t.Fatal(err)
	}
	var sizes []int
	for n := 0; n < len(long); n += sizes[len(sizes)-1] {
		c, err := in.Read()
		if err != nil || string(c.Data) != long[n:n+len(c.Data)] {
			t.Fatalf("%d バイト: %v", len(c.Data), err)
		}
		sizes = append(sizes, len(c.Data))
	}
	if len(sizes) != 3 || sizes[0] != maxDatagram {
		t.Error(sizes)
	}
	if a, b := in.Status(), out.Status(); a.State != Active || a.In != 3000 || b.Out != 3000 || b.Message != "127.0.0.1" {
		t.Errorf("%+v %+v", a, b)
	}
	in.Close()
	if _, err := in.Read(); err != io.EOF {
		t.Error(err)
	}
	for path, m := range map[string]Mode{":" + p: ReadWrite, "": Read, ":x": Read} {
		if _, err := Open(config.StreamUDPSvr, path, m, o); err == nil {
			t.Errorf("受信 %q を開けています", path)
		}
	}
	for path, m := range map[string]Mode{"127.0.0.1:" + p: Read, "127.0.0.1": Write, ":" + p: Write, "h:70000": Write} {
		if _, err := Open(config.StreamUDPCli, path, m, o); err == nil {
			t.Errorf("送信 %q を開けています", path)
		}
	}
}

// 送る側でも、相手から返ったデータを読める。受信が無くても、時間切れで切らない。
func TestReadWrite(t *testing.T) {
	p := freePort(t)
	o := options()
	o.Timeout = time.Second
	s := open(t, config.StreamTCPSvr, ":"+p, ReadWrite, o)
	c := open(t, config.StreamTCPCli, "127.0.0.1:"+p, ReadWrite, o)
	eventually(t, "接続", func() bool { return s.Status().State == Connected && c.Status().State == Connected })
	time.Sleep(1200 * time.Millisecond)
	if st := c.Status(); st.State != Connected {
		t.Fatalf("%+v", st)
	}
	for _, x := range [][2]*Stream{{s, c}, {c, s}} {
		if err := x[0].Write([]byte("data")); err != nil {
			t.Fatal(err)
		}
		expect(t, x[1], "data")
	}
}

// 遅い相手には、Write では捨てた量が分かり、WriteWait では欠けずに届く。
func TestWriteWait(t *testing.T) {
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	s := open(t, config.StreamTCPCli, l.Addr().String(), ReadWrite, options())
	peer, err := l.Accept()
	if err != nil {
		t.Fatal(err)
	}
	defer peer.Close()
	eventually(t, "接続", func() bool { return s.Status().State == Connected })
	b := make([]byte, 1<<20)
	sent := 0
	for range 2 * queueSize {
		if s.Write(b) == nil {
			sent += len(b)
		}
	}
	if d := s.Status().Dropped; d != int64(2*queueSize*len(b)-sent) || d == 0 {
		t.Errorf("捨てた量 %d、送った量 %d", d, sent)
	}
	ctx, cancel := context.WithTimeout(t.Context(), 20*time.Millisecond)
	defer cancel()
	if err := s.WriteWait(ctx, b); err != context.DeadlineExceeded {
		t.Error(err)
	}
	if err := s.Flush(ctx); err != context.DeadlineExceeded {
		t.Error(err)
	}
	got := make(chan int64, 1)
	go func() {
		n, _ := io.Copy(io.Discard, peer)
		got <- n
	}()
	for range queueSize {
		if err := s.WriteWait(t.Context(), b); err != nil {
			t.Fatal(err)
		}
	}
	if err := s.Flush(t.Context()); err != nil {
		t.Fatal(err)
	}
	s.Close()
	if n := <-got; n != int64(sent+queueSize*len(b)) {
		t.Errorf("%d バイト届きました。正しくは %d", n, sent+queueSize*len(b))
	}
}

func TestStdin(t *testing.T) {
	r, w, err := os.Pipe()
	if err != nil {
		t.Fatal(err)
	}
	o := options()
	if _, err := Open(config.StreamFile, "", Read, o); err == nil {
		t.Error("空のパスを開けています")
	}
	o.Stdin = r
	s := open(t, config.StreamFile, "", Read, o)
	if _, err := w.WriteString("part"); err != nil { // ブロックが埋まる前に届く
		t.Fatal(err)
	}
	expect(t, s, "part")
	w.Close()
	if _, err := s.Read(); err != io.EOF {
		t.Error(err)
	}
}

func TestCheckCommand(t *testing.T) {
	if err := CheckCommand("LOG\n!WAIT 1\r\n!HEX 0\n!BRATE 9600\n# !UBX\n"); err != nil {
		t.Error(err)
	}
	if err := CheckCommand("LOG\n!UBX CFG"); err == nil || err.Error() != "unsupported command: !UBX" {
		t.Error(err)
	}
}
