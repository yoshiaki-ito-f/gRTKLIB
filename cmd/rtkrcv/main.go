// Command rtkrcv は、受信機や NTRIP などから届く観測と補正を使って、リアルタイムに測位する。引数と
// 端末の命令は MALIB の rtkrcv と同じ。
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"io"
	"net"
	"os"
	"os/signal"
	"strings"
	"syscall"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/console"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/eventlog"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/rtserver"
)

const version = "rtkrcv(gRTKLIB ver.0.1.0)"

const usage = `usage: rtkrcv [option]...

 -s           start positioning on program startup
 -p port      port for the telnet console [console on the -d terminal]
 -m port      port for the solution monitor
 -d dev       terminal for the console [/dev/tty]
 -o file      configuration file [rtkrcv.conf]
 -w pwd       telnet password ("": none)
 -r level     output statistics file (0:off,1:states,2:residuals) [0]
 -t level     log level (0:off,1:errors,2:warnings,3 or more:all) [0]
 -opkf level  output PPP states to file-pppkf (0:off,1:values,2:values and variances,
              3:also the final covariance matrix) [0]
 -sta sta     station name
 -rst ds ts   reference date and time to resolve the week (ds=y/m/d ts=h:m:s)
 -ignsync     do not synchronize the times of recorded files
 -virtual     process recorded files in recorded order without waiting, then exit.
              The console is not used
 -v, -ver     print version
`

const (
	navFile   = "rtkrcv.nav"
	statFile  = "rtkrcv_%Y%m%d%h%M.stat"
	traceFile = "rtkrcv_%Y%m%d%h%M.trace"
)

func main() { os.Exit(run(os.Args[1:], os.Stdout, os.Stderr)) }

func run(args []string, stdout, stderr io.Writer) int {
	err := start(args, stdout, stderr)
	switch {
	case err == nil:
		return 0
	case errors.Is(err, flag.ErrHelp):
		fmt.Fprint(stdout, usage)
		return 0
	case !errors.Is(err, auxdata.ErrInput): // 内容は表示してある
		fmt.Fprintln(stderr, "error:", err)
	}
	return 1
}

// flags は、起動の引数。
type flags struct {
	start, ignoreSync, virtual, version bool
	port, monitor, stat, trace, filter  int
	device, config, station, password   string
	setPassword                         bool
	when                                gtime.Time
}

func parse(args []string) (f flags, err error) {
	s := flag.NewFlagSet("rtkrcv", flag.ContinueOnError)
	s.SetOutput(io.Discard)
	s.BoolVar(&f.start, "s", false, "")
	s.IntVar(&f.port, "p", 0, "")
	s.IntVar(&f.monitor, "m", 0, "")
	s.StringVar(&f.device, "d", "/dev/tty", "")
	s.StringVar(&f.config, "o", "rtkrcv.conf", "")
	s.StringVar(&f.password, "w", "", "")
	s.IntVar(&f.stat, "r", 0, "")
	s.IntVar(&f.trace, "t", 0, "")
	s.IntVar(&f.filter, "opkf", 0, "")
	s.StringVar(&f.station, "sta", "", "")
	s.BoolVar(&f.ignoreSync, "ignsync", false, "")
	s.BoolVar(&f.virtual, "virtual", false, "")
	s.BoolVar(&f.version, "v", false, "")
	s.BoolVar(&f.version, "ver", false, "")
	// -rst だけは値が2つあるので、先に取り出す。
	var rest []string
	for i := 0; i < len(args); i++ {
		if args[i] != "-rst" {
			rest = append(rest, args[i])
			continue
		}
		if i+2 >= len(args) {
			return f, errors.New("-rst needs a date and a time")
		}
		if f.when, err = gtime.ParseCalendar(strings.ReplaceAll(args[i+1], "/", " ") + " " + strings.ReplaceAll(args[i+2], ":", " ")); err != nil {
			return f, fmt.Errorf("-rst: invalid date or time: %w", err)
		}
		i += 2
	}
	if err = s.Parse(rest); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return f, err
		}
		return f, fmt.Errorf("invalid argument (-h for help): %w", err)
	}
	if s.NArg() > 0 {
		return f, fmt.Errorf("invalid argument (-h for help): %s", s.Arg(0))
	}
	s.Visit(func(x *flag.Flag) { f.setPassword = f.setPassword || x.Name == "w" })
	for _, p := range [2]int{f.port, f.monitor} {
		if p < 0 || p > 65535 {
			return f, fmt.Errorf("invalid port number: %d", p)
		}
	}
	return f, nil
}

func start(args []string, stdout, stderr io.Writer) error {
	f, err := parse(args)
	if err != nil {
		return err
	}
	if f.version {
		fmt.Fprintln(stdout, version)
		return nil
	}
	cfg, warns, err := config.Load(f.config, config.Rtkrcv)
	for _, w := range warns {
		fmt.Fprintln(stderr, "warning:", w)
	}
	if err != nil {
		return err
	}
	if f.setPassword {
		cfg.Server.Password = f.password
	}
	now := gtime.UTCToGPS(gtime.SystemClock{}.Now())
	o := rtserver.Options{Station: f.station, StatPath: statFile, StatLevel: config.StatLevel(f.stat), FilterLevel: f.filter,
		Start: f.when, IgnoreSync: f.ignoreSync, Virtual: f.virtual, Keep: rtserver.NewKeep()}
	var trace io.Writer
	if f.trace > 0 {
		t, err := os.Create(paths.Replace(traceFile, now))
		if err != nil {
			return err
		}
		defer t.Close()
		trace = t
	}
	o.Log = eventlog.New(trace, rtserver.Level(f.trace))

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM, syscall.SIGUSR2)
	defer stop()
	signal.Ignore(syscall.SIGHUP)

	app := console.NewApp(version, f.config, cfg, o)
	if f.virtual {
		return replay(ctx, app, stderr)
	}
	loadNav(o.Keep, stderr)
	if f.monitor > 0 {
		m, closeMonitor, err := console.OpenMonitor(f.monitor)
		if err != nil {
			return fmt.Errorf("cannot open monitor port: %w", err)
		}
		defer closeMonitor()
		app.Options.Monitor, app.MonitorPort = m, f.monitor
	}
	var l net.Listener
	if f.port > 0 {
		if l, err = net.Listen("tcp", fmt.Sprintf(":%d", f.port)); err != nil {
			return fmt.Errorf("cannot open console port: %w", err)
		}
		if console.WeakPassword(cfg) {
			fmt.Fprintln(stderr, "warning: telnet password is empty or the default, so anyone who can connect can control rtkrcv (set it with -w or console-passwd)")
		}
	}
	if f.start {
		// 設定や入力の問題は表示してある。端末から直して始められるので、そのまま続ける。
		if err := app.Start(stderr); err != nil {
			fmt.Fprintln(stderr, "error: cannot start positioning:", err)
		}
	}
	err = app.Run(ctx, l, f.device)
	if _, e := app.Stop(); err == nil {
		err = e
	}
	if e := saveNav(o.Keep); err == nil {
		err = e
	}
	return err
}

// replay は、記録したファイルを最後まで処理する。結果が前の実行に左右されないよう、航法データの保存
// ファイルは使わない。
func replay(ctx context.Context, app *console.App, stderr io.Writer) error {
	if err := app.Start(stderr); err != nil {
		return err
	}
	select {
	case <-app.Done():
	case <-ctx.Done():
	}
	_, err := app.Stop()
	if err == nil {
		err = ctx.Err()
	}
	return err
}

// loadNav は、前の測位の終わりに書いた航法データを読む。
func loadNav(k *rtserver.Keep, stderr io.Writer) {
	f, err := os.Open(navFile)
	if errors.Is(err, os.ErrNotExist) {
		return
	}
	if err == nil {
		defer f.Close()
		err = k.Nav.Load(f)
	}
	if err != nil {
		fmt.Fprintf(stderr, "warning: cannot read navigation data: %v\n", err)
	}
}

func saveNav(k *rtserver.Keep) error {
	f, err := os.Create(navFile)
	if err != nil {
		return fmt.Errorf("cannot write navigation data: %w", err)
	}
	err = k.Nav.Save(f)
	if e := f.Close(); err == nil {
		err = e
	}
	return err
}
