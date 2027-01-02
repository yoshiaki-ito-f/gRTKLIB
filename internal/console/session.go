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

const helpText = `start                 : start positioning
stop                  : stop positioning
restart               : restart positioning
solution [cycle]      : show solutions
status [cycle]        : show processing status
satellite [-n] [cycle]: show satellite status
observ [-n] [cycle]   : show observations
navidata [cycle]      : show navigation data
stream [cycle]        : show stream status
ssr [cycle]           : show SSR corrections
error                 : show errors and warnings
option [opt]          : show options
set opt [val]         : set an option
load [file]           : load options from a file
save [file]           : save options to a file
log [file|off]        : start or stop logging the console
help|? [path]         : show this help, or the stream path formats
exit|ctr-D            : close the console (telnet only)
shutdown              : shut down rtkrcv
!command [arg...]     : execute a shell command

cycle is the refresh interval in seconds; Ctrl-C stops it. -n is the number of
frequencies, and -GREJCIS selects satellite systems.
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
			s.printf("unknown command: %s\n", args[0])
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
		s.printf("invalid password\n")
	}
}

// confirm は、ファイルがあれば、上書きしてよいかを尋ねる。
func (s *session) confirm(path string) bool {
	if st, err := os.Stat(path); err != nil || !st.Mode().IsRegular() {
		return true
	}
	s.printf("overwrite %s? (y/n): ", path)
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
		s.printf("cannot start positioning: %v\n", err)
		return false
	}
	return true
}

func (s *session) start([]string) {
	if s.begin() {
		s.printf("positioning started\n")
	}
}

func (s *session) end() {
	switch was, err := s.Stop(); {
	case err != nil:
		s.printf("positioning stopped: %v\n", err)
	case was:
		s.printf("positioning stopped\n")
	default:
		s.printf("positioning is not running\n")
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
		s.printf("specify an option\n")
		return
	}
	it := findItem(args[1])
	if it == nil {
		s.printf("unknown option: %s\n", args[1])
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
		s.printf("invalid value: %s: %v\n", it.Name, err)
		return
	}
	s.printf("option %s changed", it.Name)
	if !strings.HasPrefix(it.Name, "console") {
		s.printf(". restart to enable it")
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
		s.printf("cannot load options: %v\n", err)
		return
	}
	s.printf("options loaded from %s. restart to enable them\n", path)
}

func (s *session) saveFile(args []string) {
	path := s.file(args)
	if !s.confirm(path) {
		return
	}
	if err := s.save(path); err != nil {
		s.printf("cannot save options: %v\n", err)
		return
	}
	s.printf("options saved to %s\n", path)
}

func (s *session) record(args []string) {
	if len(args) < 2 {
		s.printf("specify a log file\n")
		return
	}
	if args[1] == "off" {
		s.closeLog()
		s.printf("log stopped\n")
		return
	}
	if !s.confirm(args[1]) {
		return
	}
	f, err := os.Create(args[1])
	if err != nil {
		s.printf("cannot start log: %v\n", err)
		return
	}
	s.closeLog()
	s.log = f
	s.printf("log started: %s\n", args[1])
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
		s.printf("type the full word shutdown to exit rtkrcv\n")
		return
	}
	s.printf("rtkrcv shutting down\n")
	s.quit = true
	s.shutdown()
}

// shell は、シェルの命令を実行して、出力を表示する。中断の入力で終わらせる。
func (s *session) shell(cmd string) {
	if strings.TrimSpace(cmd) == "" {
		return
	}
	if _, _, c := s.state(); s.remote && WeakPassword(&c) {
		s.printf("shell commands are not allowed over telnet while the password is empty or the default\n")
		return
	}
	c := exec.Command("/bin/sh", "-c", cmd)
	r, w, err := os.Pipe()
	if err != nil {
		s.printf("cannot execute command: %v\n", err)
		return
	}
	defer r.Close()
	c.Stdout, c.Stderr = w, w
	err = c.Start()
	w.Close()
	if err != nil {
		s.printf("cannot execute command: %v\n", err)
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
		s.printf("command failed: %v\n", err)
	}
}
