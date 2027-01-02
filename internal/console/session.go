package console

import (
	"bufio"
	"bytes"
	"crypto/subtle"
	"os"
	"os/exec"
	"strconv"
	"strings"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/rtserver"
)

const (
	escClear = "\033[H\033[2J"
	escReset = "\033[0m"
	escBold  = "\033[1m"
)

const helpText = `start                 : 運転を始める
stop                  : 運転を止める
restart               : 運転を始め直す
solution [cycle]      : 解を表示
status [cycle]        : 処理の状態を表示
satellite [-n] [cycle]: 衛星の状態を表示
observ [-n] [cycle]   : 観測を表示
navidata [cycle]      : 航法データを表示
stream [cycle]        : 入出力の状態を表示
ssr [cycle]           : SSR の補正を表示
error                 : 誤りと警告を表示
option [opt]          : 設定を表示
set opt [val]         : 設定を変える
load [file]           : 設定をファイルから読む
save [file]           : 設定をファイルに書く
log [file|off]        : 端末の記録を始める、止める
help|? [path]         : この説明か、入出力のパスの書き方を表示
exit|ctr-D            : 端末を終わる(telnet だけ)
shutdown              : rtkrcv を終わる
!command [arg...]     : シェルの命令を実行する

cycle は表示を繰り返す間隔(秒)。Ctrl-C で止める。-n は周波数の数、-GREJCIS は衛星系。
`

const pathText = `serial   : port[:bit_rate[:byte[:parity(n|o|e)[:stopb[:fctr(off|rts)]]]]][#port]
file     : path[::T[::+offset][::xspeed]][::S=swap][::P=4|8]
tcpsvr   : :port
tcpcli   : addr:port
ntripsvr : :passwd@addr:port/mntpnt[:str]
ntripcli : [user[:passwd]]@addr:port/mntpnt
ntripcas : [user[:passwd]]@:port/mntpnt[:str]
`

// session は、1つの端末でのやりとり。
type session struct {
	*App
	*terminal
	quit bool
}

var commands = []struct {
	name string
	run  func(s *session, args []string)
}{
	{"start", (*session).start}, {"stop", (*session).stop}, {"restart", (*session).restart},
	{"solution", (*session).solution}, {"status", (*session).status}, {"satellite", (*session).satellite},
	{"observ", (*session).observ}, {"navidata", (*session).navidata}, {"stream", (*session).stream},
	{"ssr", (*session).ssr}, {"error", (*session).errors}, {"option", (*session).option}, {"set", (*session).change},
	{"load", (*session).loadFile}, {"save", (*session).saveFile}, {"log", (*session).record},
	{"help", (*session).help}, {"?", (*session).help}, {"exit", (*session).exit}, {"shutdown", (*session).halt},
}

func (s *session) run() {
	s.printf("\n%s** %s console (h:help) **%s\n", escBold, s.Program, escReset)
	if !s.login() {
		return
	}
	for !s.quit {
		s.printf("rtkrcv> ")
		line, ok := s.readLine()
		if !ok {
			return
		}
		if strings.HasPrefix(line, "!") {
			s.shell(line[1:])
			continue
		}
		args := strings.Fields(line)
		if len(args) == 0 {
			continue
		}
		// 短い形は、同じ文字で始まる最後の命令とみなす。MALIB と同じ。
		found := -1
		for i := range commands {
			if strings.HasPrefix(commands[i].name, args[0]) {
				found = i
			}
		}
		if found < 0 {
			s.printf("知らない命令です: %s\n", args[0])
			continue
		}
		commands[found].run(s, args)
	}
}

// WeakPassword は、telnet のパスワードが無いか、誰でも知っている既定値のままかどうかを返す。
func WeakPassword(c *config.Config) bool {
	p := c.Server.Password
	return p == "" || p == config.Default().Server.Password
}

// login は、telnet で、設定にパスワードがあれば尋ねる。
func (s *session) login() bool {
	_, _, c := s.state()
	want := c.Server.Password
	if want == "" || !s.remote {
		return true
	}
	for {
		s.printf("password: ")
		s.blind = true
		got, ok := s.readLine()
		s.blind = false
		if !ok || s.brk {
			return false
		}
		if subtle.ConstantTimeCompare([]byte(got), []byte(want)) == 1 {
			return true
		}
		if !s.wait(time.Second) { // 総当たりを遅くする
			return false
		}
		s.printf("パスワードが違います\n")
	}
}

// confirm は、ファイルがあれば、上書きしてよいかを尋ねる。
func (s *session) confirm(path string) bool {
	if st, err := os.Stat(path); err != nil || !st.Mode().IsRegular() {
		return true
	}
	s.printf("%s を上書きしますか? (y/n): ", path)
	a, ok := s.readLine()
	return ok && !s.brk && strings.HasPrefix(strings.ToLower(a), "y")
}

func (s *session) begin() bool {
	_, running, c := s.state()
	if !running {
		for _, p := range rtserver.Exists(&c, gtime.UTCToGPS(gtime.SystemClock{}.Now())) {
			if !s.confirm(p) {
				return false
			}
		}
	}
	if err := s.Start(s); err != nil {
		s.printf("運転を始められません: %v\n", err)
		return false
	}
	return true
}

func (s *session) start([]string) {
	if s.begin() {
		s.printf("運転を始めました\n")
	}
}

func (s *session) end() {
	switch was, err := s.Stop(); {
	case err != nil:
		s.printf("運転を止めました: %v\n", err)
	case was:
		s.printf("運転を止めました\n")
	default:
		s.printf("運転していません\n")
	}
}

func (s *session) stop([]string) { s.end() }

func (s *session) restart([]string) {
	s.end()
	s.start(nil)
}

// view は、表示の命令の引数。
type view struct {
	cycle   time.Duration
	nfreq   int
	systems gnss.System
}

func parseView(args []string) view {
	v := view{nfreq: 2, systems: ^gnss.System(0)}
	letters := map[rune]gnss.System{'G': gnss.GPS, 'R': gnss.GLONASS, 'E': gnss.Galileo, 'J': gnss.QZSS,
		'C': gnss.BeiDou, 'I': gnss.NavIC, 'S': gnss.SBAS}
	for _, a := range args[1:] {
		if strings.HasPrefix(a, "-") {
			if n, err := strconv.Atoi(a[1:]); err == nil {
				v.nfreq = n
				continue
			}
			var sys gnss.System
			for _, c := range a[1:] {
				sys |= letters[c]
			}
			if sys != 0 {
				v.systems = sys
			}
		} else if f, err := strconv.ParseFloat(a, 64); err == nil && f > 0 && f < 1e6 {
			v.cycle = time.Duration(f * float64(time.Second))
		}
	}
	return v
}

// repeat は、show の内容を、間隔の指定があれば、中断されるまで繰り返し表示する。
func (s *session) repeat(v view, show func(b *bytes.Buffer)) {
	for {
		var b bytes.Buffer
		if v.cycle > 0 {
			b.WriteString(escClear)
		}
		show(&b)
		_, _ = s.Write(b.Bytes())
		if v.cycle <= 0 {
			return
		}
		if !s.wait(v.cycle) {
			s.printf("\n")
			return
		}
	}
}

func (s *session) errors([]string) {
	log := s.Options.Log
	if log == nil {
		return
	}
	lines, next := log.Since(0)
	for {
		for _, l := range lines {
			s.printf("%s\n", l)
		}
		if !s.wait(100 * time.Millisecond) {
			s.printf("\n")
			return
		}
		lines, next = log.Since(next)
	}
}

func (s *session) option(args []string) {
	s.mu.Lock()
	c, modified := *s.cfg, map[string]bool{}
	for k := range s.modified {
		modified[k] = true
	}
	s.mu.Unlock()
	var all, out bytes.Buffer
	_ = writeOptions(&all, &c)
	sc := bufio.NewScanner(&all)
	for sc.Scan() {
		name, _, _ := strings.Cut(sc.Text(), " ")
		if len(args) > 1 && !strings.Contains(name, args[1]) {
			continue
		}
		mark := " "
		if modified[name] {
			mark = "*"
		}
		out.WriteString(mark + sc.Text() + "\n")
	}
	_, _ = s.Write(out.Bytes())
}

func (s *session) change(args []string) {
	if len(args) < 2 {
		s.printf("設定の項目を指定してください\n")
		return
	}
	it := findItem(args[1])
	if it == nil {
		s.printf("知らない項目です: %s\n", args[1])
		return
	}
	value := strings.Join(args[2:], " ")
	if len(args) < 3 {
		s.printf("%s: ", it.Name)
		var ok bool
		if value, ok = s.readLine(); !ok || s.brk {
			return
		}
	}
	if err := s.set(it.Name, value); err != nil {
		s.printf("値が正しくありません: %s: %v\n", it.Name, err)
		return
	}
	s.printf("%s を変えました", it.Name)
	if !strings.HasPrefix(it.Name, "console") {
		s.printf("。restart で有効になります")
	}
	s.printf("\n")
}

func (s *session) file(args []string) string {
	if len(args) > 1 {
		return args[1]
	}
	return s.ConfigPath
}

func (s *session) loadFile(args []string) {
	path := s.file(args)
	warns, err := s.load(path)
	for _, w := range warns {
		s.printf("warning: %v\n", w)
	}
	if err != nil {
		s.printf("設定を読めません: %v\n", err)
		return
	}
	s.printf("%s から設定を読みました。restart で有効になります\n", path)
}

func (s *session) saveFile(args []string) {
	path := s.file(args)
	if !s.confirm(path) {
		return
	}
	if err := s.save(path); err != nil {
		s.printf("設定を書けません: %v\n", err)
		return
	}
	s.printf("%s に設定を書きました\n", path)
}

func (s *session) record(args []string) {
	if len(args) < 2 {
		s.printf("記録するファイルを指定してください\n")
		return
	}
	if args[1] == "off" {
		s.closeLog()
		s.printf("記録を止めました\n")
		return
	}
	if !s.confirm(args[1]) {
		return
	}
	f, err := os.Create(args[1])
	if err != nil {
		s.printf("記録を始められません: %v\n", err)
		return
	}
	s.closeLog()
	s.log = f
	s.printf("記録を始めました: %s\n", args[1])
}

func (s *session) help(args []string) {
	if len(args) > 1 && strings.HasPrefix("path", args[1]) {
		s.printf("%s", pathText)
		return
	}
	s.printf("%s\n%s", s.Program, helpText)
}

func (s *session) exit([]string) { s.quit = s.remote }

func (s *session) halt(args []string) {
	if args[0] != "shutdown" { // 短い形では終わらせない
		s.printf("終わるときは、shutdown と入力してください\n")
		return
	}
	s.printf("rtkrcv を終わります\n")
	s.quit = true
	s.shutdown()
}

// shell は、シェルの命令を実行して、出力を表示する。中断の入力で終わらせる。
func (s *session) shell(cmd string) {
	if strings.TrimSpace(cmd) == "" {
		return
	}
	if _, _, c := s.state(); s.remote && WeakPassword(&c) {
		s.printf("パスワードが無いか既定値のままの telnet では、シェルの命令を実行できません\n")
		return
	}
	c := exec.Command("/bin/sh", "-c", cmd)
	r, w, err := os.Pipe()
	if err != nil {
		s.printf("命令を実行できません: %v\n", err)
		return
	}
	defer r.Close()
	c.Stdout, c.Stderr = w, w
	err = c.Start()
	w.Close()
	if err != nil {
		s.printf("命令を実行できません: %v\n", err)
		return
	}
	lines := make(chan []byte)
	stop := make(chan struct{})
	go func() {
		defer close(lines)
		for {
			b := make([]byte, 4096)
			n, err := r.Read(b)
			if err != nil {
				return
			}
			select {
			case lines <- b[:n]:
			case <-stop:
				return
			}
		}
	}()
	for open := true; open; {
		select {
		case b, ok := <-lines:
			if open = ok; ok {
				_, _ = s.Write(b)
			}
		default:
			if !s.wait(20 * time.Millisecond) {
				_ = c.Process.Kill()
				open = false
			}
		}
	}
	close(stop)
	if err := c.Wait(); err != nil {
		s.printf("命令が失敗しました: %v\n", err)
	}
}
