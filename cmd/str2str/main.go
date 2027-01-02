// Command str2str は、1つの入力に届いたデータを、いくつかの出力へ中継する。RTCM3 と BINEX は、RTCM3 の
// 別のメッセージに変換することもできる。引数は RTKLIB EX 2.5.1 の
// str2str と同じ。
package main

import (
	"context"
	"errors"
	"fmt"
	"io"
	"os"
	"os/exec"
	"os/signal"
	"strings"
	"syscall"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/command"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/convert"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/eventlog"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/relay"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

const version = "str2str(gRTKLIB ver.0.1.0)"

const usage = `usage: str2str [-in stream] [-out stream [-out stream...]] [option]...

Receives data from a stream and sends it to up to 4 streams, unchanged or converted
to RTCM 3 messages. It keeps running until it is stopped with Ctrl-C or SIGTERM.
Without -in or -out (or with an empty path), the standard input or output is used.

 -in  stream  input stream
 -out stream  output stream
   serial       : serial://port[:brate[:bsize[:parity[:stopb[:fctr]]]]][#tcp_port]
   tcp server   : tcpsvr://:port
   tcp client   : tcpcli://addr:port
   ntrip client : ntrip://[user[:passwd]@]addr[:port]/mntpnt
   ntrip server : ntrips://[:passwd@]addr[:port]/mntpnt[:str] (only out)
   ntrip caster : ntripc://[user:passwd@][:port]/mntpnt[:srctbl] (only out)
   udp server   : udpsvr://:port (only in)
   udp client   : udpcli://addr:port (only out)
   file         : [file://]path[::T][::+start][::xspeed][::S=swap]

 -log file    record the received data (before -in) or the data returned from the
              output (before -out)
 -s  msec     timeout of the input (0: none) [10000]
 -r  msec     reconnect interval [10000]
 -n  msec     interval to send GGA to the input (0: off) [0]
 -p  lat lon hgt   position for GGA and the station (deg,m)
 -px x y z    position for GGA and the station (ECEF) (m)
 -f  sec      file swap margin [30]
 -c  file     command file for the input
 -c1 file ... -c4 file   command file for output 1 to 4
 -b  n        relay data returned from output n back to the input [0]
 -x  addr     NTRIP proxy address (host:port)
 -d  msec     interval to show the status [5000]
 -t  level    log level (0:off,1:errors,2:warnings,3 or more:all) [0]
 -fl file     log file [str2str_%Y%m%d%h%M.trace]
 -virtual     process a recorded file without waiting, then exit
 --daemon     detach from the terminal
 --version    print version
 -h           print this help

conversion: add the format to both paths, such as -in in.bnx#binex -out out.rtcm3#rtcm3
  Input formats are rtcm3 and binex. The output format is rtcm3.

 -msg "type[(tint)][,type[(tint)]...]"   messages for the following -out [1004,1019]
      tint is the interval in seconds. Without it, observations and ephemerides are
      sent when received, and station messages every 30 s.
      observation : 1001-1004, 1009-1012, and MSM1-7 (1071-1077 GPS, 1081- GLONASS,
                    1091- Galileo, 1101- SBAS, 1111- QZSS, 1121- BeiDou, 1131- NavIC)
      ephemeris   : 1019 GPS, 1020 GLONASS, 1041 NavIC, 1042 BeiDou, 1044 QZSS,
                    1045/1046 Galileo F/NAV and I/NAV
      station     : 1005-1008, 1013, 1033, 1230
 -sta id      station ID. With it, -p, -a and -i are used instead of the input values
 -p, -px      station position for 1005 and 1006
 -a  type[,serial[,setup]]      antenna
 -i  type[,version[,serial]]    receiver
 -opt opt     receiver options of the input

command file: start, stop and periodic commands separated by lines beginning with @.
  Lines beginning with # are comments. A periodic command ends with its interval in
  ms (#1000). !WAIT ms, !BRATE bps and !HEX bytes are also available.
`

const (
	traceFile  = "str2str_%Y%m%d%h%M.trace"
	daemonFile = "str2str_%Y%m%d%h%M.log"
)

func main() { os.Exit(run(os.Args[1:], os.Stdout, os.Stderr)) }

func run(args []string, stdout, stderr io.Writer) int {
	err := start(args, stdout, stderr)
	if err == nil {
		return 0
	}
	if !errors.Is(err, auxdata.ErrInput) { // 内容は表示してある
		fmt.Fprintln(stderr, "error:", err)
	}
	return 1
}

func start(args []string, stdout, stderr io.Writer) error {
	f, err := parse(args)
	switch {
	case err != nil:
		return err
	case f.help:
		_, _ = io.WriteString(stdout, usage)
		return nil
	case f.version:
		fmt.Fprintln(stdout, version)
		return nil
	}
	r := &auxdata.Report{W: stderr}
	o := options(&f, r)
	relay.Check(&o, r)
	if err := r.Err(); err != nil {
		return err
	}
	if f.daemon {
		return detach(args, stdout)
	}
	now := systemGPST()
	var trace io.Writer
	if f.trace > 0 {
		name := f.traceFile
		if name == "" {
			name = traceFile
		}
		t, err := os.Create(paths.Replace(name, now))
		if err != nil {
			return fmt.Errorf("cannot create log file: %w", err)
		}
		defer t.Close()
		trace = t
	}
	o.Log = eventlog.New(trace, eventlog.Level(f.trace))

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	signal.Ignore(syscall.SIGHUP)
	// 標準出力の相手が終わったら、終わりの処理をしてから止まる。
	signal.Ignore(syscall.SIGPIPE)

	s, err := relay.Start(o, r)
	if err != nil {
		return err
	}
	fmt.Fprintln(stderr, "stream server start")
	show(ctx, s, time.Duration(f.display)*time.Millisecond, stderr)
	finished := ctx.Err() == nil
	err = s.Stop()
	fmt.Fprintln(stderr, status(systemGPST(), s.Status()))
	fmt.Fprintln(stderr, "stream server stop")
	if err == nil && f.virtual && !finished {
		err = errors.New("interrupted before the end of the input")
	}
	return err
}

func systemGPST() gtime.Time { return gtime.UTCToGPS(gtime.SystemClock{}.Now()) }

// options は、引数を中継の設定に直す。
func options(f *flags, r *auxdata.Report) relay.Options {
	for _, w := range f.warnings {
		r.Warnf("%s", w)
	}
	end := func(e *endpoint) relay.Endpoint {
		v := relay.Endpoint{Type: e.kind, Path: e.path, Log: e.log}
		if e.command != "" {
			var err error
			if v.Commands, err = command.Read(e.command); err != nil {
				r.Errorf("cannot read receiver command file: %v", err)
			}
		}
		return v
	}
	ms := func(v int) time.Duration { return time.Duration(v) * time.Millisecond }
	o := relay.Options{Input: end(&f.in), NMEA: ms(f.nmea), Position: f.position, RelayBack: f.relayBack, Virtual: f.virtual,
		Stream: stream.Options{Timeout: ms(f.timeout), Reconnect: ms(f.reconnect), Proxy: f.proxy, SwapMargin: float64(f.swap), Stdin: os.Stdin}}
	for i := range f.out {
		o.Outputs = append(o.Outputs, end(&f.out[i]))
	}
	conversionOptions(f, &o, r)
	if f.nmea > 0 && !f.setPosition {
		r.Errorf("-n needs a position (-p or -px)")
	}
	if f.daemon {
		for _, e := range append([]endpoint{f.in}, f.out...) {
			if e.kind == config.StreamFile && e.path == "" {
				r.Errorf("--daemon cannot use the standard input or output: give both -in and -out")
				break
			}
		}
	}
	return o
}

// conversionOptions は、形式の変換の設定を o に加える。
func conversionOptions(f *flags, o *relay.Options, r *auxdata.Report) {
	used := false
	for i, e := range f.out {
		if e.format == "" {
			continue
		}
		used = true
		if e.format != "rtcm3" {
			r.Errorf("output%d: output format must be rtcm3: #%s", i+1, e.format)
			continue
		}
		var err error
		if o.Outputs[i].Convert, err = convert.ParseMessages(e.message); err != nil {
			r.Errorf("output%d: -msg: %v", i+1, err)
		}
	}
	if !used {
		return
	}
	c, a, v := &o.Convert, &f.convert.antenna, &f.convert.receiver
	switch f.in.format {
	case "rtcm3":
		c.Format = config.InputRTCM3
	case "binex":
		c.Format = config.InputBINEX
	default: // relay.Check が知らせる
	}
	c.Codes, c.StationID = f.convert.options, f.convert.station
	number, _ := setup(a[2])
	c.Station = gnss.Station{Pos: f.position, Antenna: a[0], AntennaSerial: a[1], AntennaSetup: number, Receiver: v[0], ReceiverVersion: v[1], ReceiverSerial: v[2]}
	if p := f.in.path; f.in.kind == config.StreamFile && p != "" && !f.virtual && !strings.Contains(p, "::T") {
		r.Warnf("messages sent at intervals follow the computer clock: use -virtual to convert a recorded file")
	}
}

// show は、中継が終わるか ctx が終わるまで、状態を一定の間隔で表示する。
func show(ctx context.Context, s *relay.Server, interval time.Duration, w io.Writer) {
	t := time.NewTicker(interval)
	defer t.Stop()
	for {
		fmt.Fprintln(w, status(systemGPST(), s.Status()))
		select {
		case <-t.C:
		case <-s.Done():
			return
		case <-ctx.Done():
			return
		}
	}
}

// status は、状態の1行を作る。書式は RTKLIB と同じ。送れなかったデータがあれば、その量を加える。
func status(now gtime.Time, list []stream.Status) string {
	letters := []byte(strings.Repeat("-", maxOutputs+1))
	var msg strings.Builder
	for i, s := range list {
		letters[i] = "E-WCC"[s.State+1]
		if s.Message != "" {
			fmt.Fprintf(&msg, "(%d) %s ", i, s.Message)
		}
		if s.Dropped > 0 {
			fmt.Fprintf(&msg, "(%d) %d B dropped ", i, s.Dropped)
		}
	}
	return strings.TrimRight(fmt.Sprintf("%s [%s] %10d B %7d bps %s", now.Format(0), letters, list[0].In, list[0].InBPS, msg.String()), " ")
}

// detach は、端末から切り離したプロセスとして、自分を起動し直す。
func detach(args []string, stdout io.Writer) error {
	name := paths.Replace(daemonFile, systemGPST())
	log, err := os.Create(name)
	if err != nil {
		return fmt.Errorf("cannot create log file: %w", err)
	}
	defer log.Close()
	self, err := os.Executable()
	if err != nil {
		return err
	}
	var rest []string
	for _, a := range args {
		if a != "--daemon" && a != "--deamon" {
			rest = append(rest, a)
		}
	}
	c := exec.Command(self, rest...)
	c.Stdout, c.Stderr = log, log
	c.SysProcAttr = &syscall.SysProcAttr{Setsid: true}
	if err := c.Start(); err != nil {
		return fmt.Errorf("cannot start in the background: %w", err)
	}
	fmt.Fprintf(stdout, "started in the background (process %d, log %s)\n", c.Process.Pid, name)
	return c.Process.Release()
}
