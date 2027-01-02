package rtserver

import (
	"bytes"
	"fmt"
	"math"
	"net"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/binex/binextest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

var (
	roverPos = coord.Geodetic{Lat: 38.25 * coord.Deg, Lon: 140.84 * coord.Deg, H: 150}.ECEF()
	basePos  = coord.Geodetic{Lat: 38.26 * coord.Deg, Lon: 140.84 * coord.Deg, H: 120}.ECEF()
	first    = enginetest.T0.Add(600)
)

// signal は、位置 pos の受信機が時刻 t に送る観測を返す。
func signal(pos coord.ECEF, t gtime.Time) []byte {
	obs := enginetest.Observe(enginetest.Constellation(), pos, [3]float64{}, t, 1000, 0)
	n := 0
	for _, o := range obs {
		if o.Sat.System() == gnss.GPS {
			obs[n] = o
			n++
		}
	}
	return binextest.Observations(t, obs[:n])
}

// ephemerides は、GPS の放送暦を返す。
func ephemerides() (b []byte) {
	for _, e := range enginetest.Constellation().Eph {
		if e.Sat.System() == gnss.GPS {
			b = append(b, binextest.GPS(&e)...)
		}
	}
	return b
}

// testClock は、記録したファイルを作るための時計。
type testClock struct{ t gtime.Time }

func (c *testClock) GPST() gtime.Time { return c.t }
func (c *testClock) Tick() int64      { return int64(math.Round(c.t.Sub(enginetest.T0) * 1000)) }

// recordFile は、時刻 t から n 秒間の受信を記録したファイルを作る。
func recordFile(t *testing.T, path string, pos coord.ECEF, start gtime.Time, n int, delay float64) {
	t.Helper()
	c := &testClock{start}
	s, err := stream.Open(config.StreamFile, path+"::T", stream.Write, stream.Options{Clock: c})
	if err != nil {
		t.Fatal(err)
	}
	if err := s.Write(ephemerides()); err != nil {
		t.Fatal(err)
	}
	for i := range n {
		at := start.Add(float64(i))
		c.t = at.Add(delay)
		if err := s.Write(signal(pos, at)); err != nil {
			t.Fatal(err)
		}
	}
	s.Close()
}

func testConfig(t *testing.T, text string) *config.Config {
	t.Helper()
	c := config.Default()
	w, err := c.Read(strings.NewReader("pos1-posmode=single\npos1-navsys=1\npos1-ionoopt=brdc\npos1-tropopt=saas\npos1-frequency=l1\nout-timendec=3\n"+
		"pos1-ionoopt=off\npos2-ign_chierr=on\ninpstr1-type=file\ninpstr1-format=binex\n"+text), "test", config.Rtkrcv)
	if err != nil || len(w) > 0 {
		t.Fatal(w, err)
	}
	return c
}

func start(t *testing.T, o Options) (*Server, *bytes.Buffer) {
	t.Helper()
	var msg bytes.Buffer
	o.Message = &msg
	if o.Keep == nil {
		o.Keep = NewKeep()
	}
	if o.Log == nil {
		o.Log = NewLog(nil, 0)
	}
	s, err := Start(o)
	if err != nil {
		t.Fatalf("%v\n%s", err, msg.String())
	}
	t.Cleanup(func() { _ = s.Stop() })
	return s, &msg
}

func finish(t *testing.T, s *Server) {
	t.Helper()
	select {
	case <-s.Done():
	case <-time.After(30 * time.Second):
		t.Fatal("終わりません")
	}
	if err := s.Stop(); err != nil {
		t.Fatal(err)
	}
}

func lines(t *testing.T, path string) []string {
	t.Helper()
	b, err := os.ReadFile(path)
	if err != nil {
		t.Fatal(err)
	}
	return strings.Split(strings.TrimRight(string(b), "\r\n"), "\n")
}

// 記録したファイルの再生は、何度行っても同じ結果になり、受信したデータをそのまま記録する。
func TestReplay(t *testing.T) {
	dir := t.TempDir()
	rover, base := dir+"/r.bnx", dir+"/b.bnx"
	recordFile(t, rover, roverPos, first, 30, 0.2)
	recordFile(t, base, basePos, first.Add(-5), 30, 0.1)
	p := basePos.Geodetic()
	text := fmt.Sprintf("pos1-posmode=dgps\ninpstr1-path=%s::T\ninpstr2-type=file\ninpstr2-format=binex\ninpstr2-path=%s::T\n"+
		"outstr1-type=file\noutstr2-type=file\noutstr2-format=nmea\nlogstr1-type=file\nant2-postype=llh\nant2-pos1=%.9f\nant2-pos2=%.9f\nant2-pos3=%.4f\n",
		rover, base, coord.ToDeg(p.Lat), coord.ToDeg(p.Lon), p.H)
	var results [2]string
	for i := range results {
		out := fmt.Sprintf("%s/%d", dir, i)
		c := testConfig(t, text+fmt.Sprintf("outstr1-path=%[1]s.pos\noutstr2-path=%[1]s.nmea\nlogstr1-path=%[1]s.log\n", out))
		s, _ := start(t, Options{Config: c, Virtual: true, StatPath: out + ".stat", StatLevel: config.StatResidual})
		finish(t, s)
		for _, ext := range []string{".pos", ".nmea", ".stat", ".log"} {
			b, err := os.ReadFile(out + ext)
			if err != nil || len(b) == 0 {
				t.Fatal(ext, err)
			}
			results[i] += string(b)
		}
		got, _ := os.ReadFile(out + ".log")
		want, _ := os.ReadFile(rover)
		if !bytes.Equal(got, want) {
			t.Error("記録したデータが違います")
		}
		st := s.Status()
		if st.Epochs != 30 || st.Counts[0].Obs != 30 || st.Counts[1].Obs != 30 || st.Counts[0].Eph != 24 || st.Counts[0].Errors != 0 {
			t.Errorf("%d %+v", st.Epochs, st.Counts)
		}
		sol := st.Result.Solution
		if d := sol.Pos.Sub(roverPos).Norm(); sol.Status != solution.DGPS || d > 0.5 || math.Abs(sol.Time.Sub(first)-29) > 0.1 {
			t.Errorf("%+v、誤差 %.3f m", sol, d)
		}
		if n := len(s.TakeSolutions()); n != 30 || len(s.TakeSolutions()) != 0 {
			t.Errorf("表示用の解 %d 件", n)
		}
	}
	if results[0] != results[1] {
		t.Error("同じ記録の再生で、結果が変わりました")
	}
	if l := lines(t, dir+"/0.pos"); len(l) != 32 || !strings.HasPrefix(l[0], "%") {
		t.Errorf("%d 行: %s", len(l), l[0])
	}
}

// 問題のある入力では始めず、出力のファイルも作らない。
func TestStartErrors(t *testing.T) {
	dir := t.TempDir()
	rover, later := dir+"/r.bnx", dir+"/later.bnx"
	recordFile(t, rover, roverPos, first, 3, 0.2)
	recordFile(t, later, basePos, first.Add(7200), 3, 0.1)
	in := "inpstr1-path=" + rover + "::T\n"
	for _, x := range []struct{ name, text, want string }{
		{"ファイルなし", "inpstr1-path=" + dir + "/none\n", "cannot open file"},
		{"時刻タグなし", "inpstr1-path=" + rover + ".tag::T\n", "cannot open time-tag file"},
		{"ローバーなし", "inpstr1-type=off\n", "no rover input"},
		{"期間が違う", in + "inpstr2-type=file\ninpstr2-format=binex\ninpstr2-path=" + later + "::T\n", "do not overlap"},
		{"局所補正", in + "inpstr2-type=file\ninpstr2-format=stat\ninpstr2-path=" + rover + "\n", "local corrections"},
		{"未対応の形式", in + "inpstr2-type=file\ninpstr2-format=ubx\ninpstr2-path=" + rover + "\n", "inpstr2-format=ubx"},
		{"基準局の入力なし", in + "pos1-posmode=dgps\n", "needs a base station input"},
		{"アンテナのファイルなし", in + "file-satantfile=" + dir + "/none.atx\n", "satellite antenna file not found"},
		{"通信", "inpstr1-type=tcpcli\ninpstr1-path=127.0.0.1:1\n", "-virtual"},
		{"命令のファイルなし", in + "file-cmdfile1=" + dir + "/none.cmd\n", "receiver command file"},
		{"アンテナの型", in + "pos1-posmode=ppp-kine\npos1-ionoopt=dual-freq\npos1-frequency=l1+2\nant1-anttype=*\n", "ant1-anttype"},
	} {
		out := dir + "/out.pos"
		c := testConfig(t, x.text+"outstr1-type=file\noutstr1-path="+out+"\n")
		var msg bytes.Buffer
		s, err := Start(Options{Config: c, Virtual: true, Keep: NewKeep(), Log: NewLog(nil, 0), Message: &msg})
		if err == nil {
			_ = s.Stop()
		}
		if err == nil || !strings.Contains(msg.String(), x.want) {
			t.Errorf("%s: %v %s", x.name, err, msg.String())
		}
		if _, err := os.Stat(out); err == nil {
			t.Errorf("%s: 出力のファイルを作りました", x.name)
			os.Remove(out)
		}
	}
}

// station は、観測を送る受信機か基準局の代わり。つなぎ直しを受け付ける。
type station struct {
	l     net.Listener
	conns chan net.Conn
}

func listen(t *testing.T, addr string) *station {
	t.Helper()
	l, err := net.Listen("tcp", addr)
	if err != nil {
		t.Fatal(err)
	}
	s := &station{l, make(chan net.Conn, 4)}
	t.Cleanup(func() { l.Close() })
	go func() {
		for {
			c, err := l.Accept()
			if err != nil {
				return
			}
			s.conns <- c
		}
	}()
	return s
}

func (s *station) accept(t *testing.T) net.Conn {
	t.Helper()
	select {
	case c := <-s.conns:
		t.Cleanup(func() { c.Close() })
		return c
	case <-time.After(20 * time.Second):
		t.Fatal("つながりません")
		return nil
	}
}

func eventually(t *testing.T, what string, f func() bool) {
	t.Helper()
	for end := time.Now().Add(20 * time.Second); time.Now().Before(end); time.Sleep(5 * time.Millisecond) {
		if f() {
			return
		}
	}
	t.Fatalf("待っても成り立ちません: %s", what)
}

// 基準局とローバーの接続が切れても、止まらずに続け、つながり直すと元の種類の解に戻る。
func TestReconnect(t *testing.T) {
	rover, base := listen(t, "127.0.0.1:0"), listen(t, "127.0.0.1:0")
	dir := t.TempDir()
	if err := os.WriteFile(dir+"/cmd", []byte("START\n@\nBYE\n@\nPOLL # 200\n"), 0o666); err != nil {
		t.Fatal(err)
	}
	p := basePos.Geodetic()
	c := testConfig(t, fmt.Sprintf("pos1-posmode=dgps\npos2-maxage=3\nmisc-timeout=2000\nmisc-reconnect=1000\n"+
		"inpstr1-type=tcpcli\ninpstr1-path=%s\ninpstr2-type=tcpcli\ninpstr2-format=binex\ninpstr2-path=%s\nfile-cmdfile1=%s/cmd\n"+
		"inpstr2-nmeareq=latlon\ninpstr2-nmealat=38\ninpstr2-nmealon=140\ninpstr2-nmeahgt=10\nmisc-nmeacycle=1000\n"+
		"ant2-postype=llh\nant2-pos1=%.9f\nant2-pos2=%.9f\nant2-pos3=%.4f\n",
		rover.l.Addr(), base.l.Addr(), dir, coord.ToDeg(p.Lat), coord.ToDeg(p.Lon), p.H))
	s, _ := start(t, Options{Config: c, Start: first})
	r, b := rover.accept(t), base.accept(t)
	eph := ephemerides()
	send := func(c net.Conn, d []byte) {
		t.Helper()
		if _, err := c.Write(d); err != nil {
			t.Fatal(err)
		}
	}
	send(r, eph)
	n := 0
	// step は、次の1秒の観測を送って、解の種類を確かめる。
	step := func(base net.Conn, want solution.Status) {
		t.Helper()
		at := first.Add(float64(n))
		n++
		if base != nil {
			before := s.Status().Counts[1].Obs
			send(base, signal(basePos, at))
			eventually(t, "基準局の観測", func() bool { return s.Status().Counts[1].Obs > before })
		}
		send(r, signal(roverPos, at))
		eventually(t, "ローバーの観測", func() bool { return s.Status().Epochs == n })
		if got := s.Status().Result.Solution.Status; got != want {
			t.Errorf("%d 秒目の解の種類は %d、正しくは %d", n, got, want)
		}
	}
	for range 3 {
		step(b, solution.DGPS)
	}

	// 基準局が切れると、補正が古くなるまでは続け、その後は解を出さない。
	b.Close()
	for range 3 {
		step(nil, solution.DGPS)
	}
	step(nil, solution.None)
	b = base.accept(t)
	step(b, solution.DGPS)

	// ローバーが切れても、つながり直せば続ける。壊れたデータの途中からでもよい。
	r.Close()
	r = rover.accept(t)
	send(r, append([]byte{0xE2, 0x7F, 9}, bytes.Repeat([]byte{1}, 64)...))
	step(b, solution.DGPS)

	// 受信機への命令と、基準局への位置の知らせ。
	read := func(c net.Conn, want string) {
		t.Helper()
		var got []byte
		buf := make([]byte, 1024)
		_ = c.SetReadDeadline(time.Now().Add(10 * time.Second))
		for !strings.Contains(string(got), want) {
			k, err := c.Read(buf)
			if err != nil {
				t.Fatalf("%q が届きません: %q %v", want, got, err)
			}
			got = append(got, buf[:k]...)
		}
	}
	read(r, "POLL\r\nPOLL\r\n")
	read(b, "$GNGGA,")
	read(b, "3800.0000000,N,14000.0000000,E,1,")
	done := make(chan error, 1)
	go func() { done <- s.Stop() }()
	read(r, "BYE\r\n")
	if err := <-done; err != nil {
		t.Error(err)
	}
	if l, _ := s.log.Since(0); len(l) == 0 {
		t.Error("解が無くなったことを知らせていません")
	}
}

// 止めて始め直しても、受けてあった放送暦と基準局の平均を使う。
func TestRestart(t *testing.T) {
	dir := t.TempDir()
	recordFile(t, dir+"/a", roverPos, first, 5, 0.1)
	k := NewKeep()
	text := "pos1-posmode=dgps\nant2-postype=single\nant2-initrst=off\ninpstr2-type=file\ninpstr2-format=binex\ninpstr2-path=" + dir + "/b::T\n"
	recordFile(t, dir+"/b", basePos, first, 5, 0)
	s, _ := start(t, Options{Config: testConfig(t, text+"inpstr1-path="+dir+"/a::T\n"), Virtual: true, Keep: k})
	finish(t, s)
	if d := k.Base.Sub(basePos).Norm(); k.BaseCount != 5 || d > 5 {
		t.Errorf("基準局の平均 %d 回、誤差 %.3f m", k.BaseCount, d)
	}
	// 放送暦の無い記録。
	c := &testClock{first.Add(10)}
	w, err := stream.Open(config.StreamFile, dir+"/c::T", stream.Write, stream.Options{Clock: c})
	if err != nil {
		t.Fatal(err)
	}
	if err := w.Write(signal(roverPos, c.t)); err != nil {
		t.Fatal(err)
	}
	w.Close()
	s, _ = start(t, Options{Config: testConfig(t, "inpstr1-path="+dir+"/c::T\n"), Virtual: true, Keep: k})
	finish(t, s)
	if r := s.Status().Result; r == nil || r.Solution.Status != solution.Single {
		t.Errorf("%+v", r)
	}
}

// panicker は、3バイトごとに内部の誤りを起こす解読器。
type panicker struct{ n int }

func (p *panicker) Byte(byte) decode.Event {
	if p.n++; p.n%3 == 0 {
		panic("試験")
	}
	return decode.None
}

// 解読器の内部の誤りでは、止まらずに、作り直して続ける。
func TestPanic(t *testing.T) {
	dir := t.TempDir()
	recordFile(t, dir+"/a", roverPos, first, 3, 0.1)
	s, _ := start(t, Options{Config: testConfig(t, "inpstr1-path="+dir+"/a::T\n"), Virtual: true})
	finish(t, s)
	in := &input{index: 0, format: config.InputBINEX, opt: decode.Options{Clock: s.clock}, dec: new(panicker)}
	before := s.epochs
	s.receive(in, append([]byte{1, 2, 3}, signal(roverPos, first.Add(5))...))
	if in.counts.Errors != 1 || s.epochs != before+1 || s.last.Solution.Status != solution.Single {
		t.Errorf("%+v %d %+v", in.counts, s.epochs, s.last)
	}
}

// 先の時刻の観測が1度届いても、正しい時刻の観測が続けば、測位に戻る。
func TestTimeJump(t *testing.T) {
	dir := t.TempDir()
	recordFile(t, dir+"/a", roverPos, first, 3, 0.1)
	s, _ := start(t, Options{Config: testConfig(t, "inpstr1-path="+dir+"/a::T\n"), Virtual: true})
	finish(t, s)
	in := &input{index: 0, format: config.InputBINEX, opt: decode.Options{Clock: s.clock}}
	in.dec = newDecoder(in.format, in.opt)
	s.receive(in, signal(roverPos, first.Add(3600)))
	before := s.epochs
	for i := range maxBehind + 5 {
		s.receive(in, signal(roverPos, first.Add(float64(10+i))))
	}
	if s.epochs != before+6 || s.last.Solution.Status != solution.Single {
		t.Errorf("%d エポック、%+v", s.epochs-before, s.last.Solution)
	}
}

func TestStationPos(t *testing.T) {
	g := coord.Geodetic{Lat: 0, Lon: 0, H: 0}
	sta := &gnss.Station{Pos: g.ECEF(), Delta: [3]float64{1, 2, 3}, Height: 9}
	if d := stationPos(sta).Sub(sta.Pos); d.Sub(coord.ECEF{3, 1, 2}).Norm() > 1e-6 {
		t.Error(d)
	}
	sta.DeltaECEF = true
	if d := stationPos(sta).Sub(sta.Pos); d.Sub(coord.ECEF{-8, 2, 3}).Norm() > 1e-6 {
		t.Error(d)
	}
}

func TestReadCommands(t *testing.T) {
	path := filepath.Join(t.TempDir(), "x")
	if err := os.WriteFile(path, []byte("A\nB\n@\nC\n@\nD #5000\nE\n\n@x\nF\n"), 0o666); err != nil {
		t.Fatal(err)
	}
	c, err := readCommands(path)
	if err != nil || c.start != "A\nB\n" || c.stop != "C\n" || len(c.periodic) != 2 || c.periodic[0] != (periodicCommand{text: "D", period: 5000}) ||
		c.periodic[1] != (periodicCommand{text: "E", period: 1000}) {
		t.Errorf("%+v %v", c, err)
	}
}

func TestLog(t *testing.T) {
	var b bytes.Buffer
	l := NewLog(&b, Warning)
	for i := range logSize + 5 {
		l.Printf(Warning, "t", "%d", i)
	}
	l.Printf(Info, "t", "x")
	all, next := l.Since(0)
	if next != logSize+5 || all[len(all)-1] != "t warning: 1004" || len(all) > logSize || strings.Contains(b.String(), "x") {
		t.Errorf("%d %d %s", len(all), next, all[len(all)-1])
	}
	if more, _ := l.Since(next); len(more) != 0 || l.End() != next {
		t.Error(more)
	}
}
