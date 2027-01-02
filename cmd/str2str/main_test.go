package main

import (
	"os"
	"os/exec"
	"path/filepath"
	"reflect"
	"strings"
	"syscall"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// TestMain は、試験の実行ファイルを str2str としても使えるようにする。
func TestMain(m *testing.M) {
	if os.Getenv("STR2STR_TEST") != "" {
		main()
	}
	os.Exit(m.Run())
}

func TestParseStream(t *testing.T) {
	for in, want := range map[string]endpoint{
		"":                            {kind: config.StreamFile},
		"a/b.ubx#ubx":                 {kind: config.StreamFile, path: "a/b.ubx", format: "ubx"},
		"file://a::T#rtcm3":           {kind: config.StreamFile, path: "a::T", format: "rtcm3"},
		"serial://ttyS0:9600#3000":    {kind: config.StreamSerial, path: "ttyS0:9600#3000"},
		"serial://ttyS0#3000#sbf":     {kind: config.StreamSerial, path: "ttyS0#3000", format: "sbf"},
		"ntrips://:pw@h:2101/M:s#nov": {kind: config.StreamNTRIPSvr, path: ":pw@h:2101/M:s", format: "nov"},
		"ntrip://u:p@h/M":             {kind: config.StreamNTRIPCli, path: "u:p@h/M"},
		"ntripc://:2101/M":            {kind: config.StreamNTRIPCas, path: ":2101/M"},
		"udpcli://h:1":                {kind: config.StreamUDPCli, path: "h:1"},
	} {
		if got, err := parseStream(in); err != nil || got != want {
			t.Errorf("%s: %+v %v", in, got, err)
		}
	}
	for _, in := range []string{"ftp://h/a", "a#rtcm4", "tcpsvr://:1#2"} {
		if _, err := parseStream(in); err == nil {
			t.Errorf("%s の誤りを見逃しています", in)
		}
	}
}

func TestParse(t *testing.T) {
	f, err := parse(strings.Fields("-log l0 -in tcpcli://h:1 -msg 1077(1) -log l1 -out a -out b -s 1 -r 2 -n 3 -f 4 -c c0 -c2 c2 -p -35 139.5 10 " +
		"-o 1 2 -3 -sta 12 -opt -GL2X=0.25 -a ANT,SN,7 -i RCV,1.0 -b 2 -x p:1 -t 3 -fl t -d 6 -virtual --deamon -l dir -log z"))
	if err != nil {
		t.Fatal(err)
	}
	want := flags{in: endpoint{kind: config.StreamTCPCli, path: "h:1", log: "l0", command: "c0"},
		out:     []endpoint{{kind: config.StreamFile, path: "a", log: "l1", message: "1077(1)"}, {kind: config.StreamFile, path: "b", command: "c2", message: "1077(1)"}},
		convert: conversion{station: 12, options: "-GL2X=0.25", antenna: [3]string{"ANT", "SN", "7"}, receiver: [3]string{"RCV", "1.0"}},
		timeout: 1, reconnect: 2, nmea: 3, swap: 4, display: 6, relayBack: 2,
		position: coord.Geodetic{Lat: -35 * coord.Deg, Lon: 139.5 * coord.Deg, H: 10}.ECEF(), setPosition: true, proxy: "p:1", trace: 3, traceFile: "t",
		daemon: true, virtual: true, warnings: []string{"-o is not used", "-l is not used", "log is ignored because no -in or -out follows it: z"}}
	if !reflect.DeepEqual(f, want) {
		t.Errorf("%+v\n%+v", f, want)
	}
	if f, err = parse(nil); err != nil || len(f.out) != 1 || f.in != (endpoint{kind: config.StreamFile}) || f.timeout != 10000 || f.swap != 30 {
		t.Errorf("%+v %v", f, err)
	}
}

func TestMessages(t *testing.T) {
	t.Chdir(t.TempDir())
	for name, text := range map[string]string{"in": "x", "cmd": "!UBX CFG\n"} {
		if err := os.WriteFile(name, []byte(text), 0o666); err != nil {
			t.Fatal(err)
		}
	}
	for args, want := range map[string]string{
		"-h":                                  "usage: str2str",
		"--version":                           version,
		"-q":                                  "error: invalid argument",
		"-in":                                 "error: -in needs 1 value(s)",
		"-in a -in b":                         "error: -in can be given only once",
		"-p 1 2":                              "error: -p needs 3 value(s)",
		"-p 91 0 0":                           "error: -p: latitude",
		"-px 1 2 x":                           "error: -px: invalid value: x",
		"-s -1":                               "error: -s: invalid value: -1",
		"-out 1 -out 2 -out 3 -out 4 -out 5":  "error: too many -out",
		"-in in#ubx5":                         "error: -in: unknown format: #ubx5",
		"-c2 cmd -out a":                      "error: -c2: there is no output 2",
		"-in in -out a#rtcm3":                 "error: output1: format conversion needs the input format #rtcm3 or #binex",
		"-in in#ubx -out a#rtcm3":             "error: output1: format conversion needs the input format #rtcm3 or #binex",
		"-in in#rtcm3 -out a#rtcm2":           "error: output1: output format must be rtcm3: #rtcm2",
		"-in in#rtcm3 -msg 1057 -out a#rtcm3": "error: output1: -msg: unsupported message: 1057",
		"-in in#rtcm3 -out a -msg 1077(x) -out b#rtcm3": "error: output2: -msg: invalid message: 1077(x)",
		"-in in#rtcm3 -out a#rtcm3 -c none":             "warning: messages sent at intervals follow the computer clock",
		"-sta 4096":                                     "error: -sta: up to 4095",
		"-a A,B,x":                                      "error: -a: invalid antenna setup: x",
		"-i A,B,C,D":                                    "error: -i: up to 3 items",
		"-in in -out a -c none":                         "error: cannot read receiver command file",
		"-in in -out a -c cmd":                          "error: input command file: unsupported command: !UBX",
		"-in in -out a -n 1000":                         "error: -n needs a position",
		"-in in --daemon":                               "error: --daemon cannot use",
		"-in tcpcli://h:1 -out a -virtual":              "error: -virtual needs a file input",
		"-in tcpcli://h -out a":                         "error: cannot open input: address must be host:port",
	} {
		var stdout, stderr strings.Builder
		code := run(strings.Fields(args), &stdout, &stderr)
		if ok := args == "-h" || args == "--version"; (code == 0) != ok || !strings.Contains(stdout.String()+stderr.String(), want) {
			t.Errorf("%q: 終了コード %d: %s%s", args, code, stdout.String(), stderr.String())
		}
	}
	if _, err := os.Stat("a"); err == nil {
		t.Error("始めないのに、出力のファイルを作っています")
	}
}

func TestStatus(t *testing.T) {
	got := status(gtime.Date(2026, 8, 5, 1, 2, 3), []stream.Status{{State: stream.Active, In: 1234, InBPS: 56, Message: "h"}, {State: stream.Waiting, Dropped: 7},
		{State: stream.Failed, Message: "e"}})
	if want := "2026/08/05 01:02:03 [CWE--]       1234 B      56 bps (0) h (1) 7 B dropped (2) e"; got != want {
		t.Errorf("%q", got)
	}
}

func child(args ...string) *exec.Cmd {
	c := exec.Command(os.Args[0], args...)
	c.Env = append(os.Environ(), "STR2STR_TEST=1")
	return c
}

// 標準入力から標準出力へ渡し、入力が終わっても、止めるまで動く。
func TestPipe(t *testing.T) {
	c := child("-d", "50")
	c.Stdin = strings.NewReader("hello")
	var stdout, stderr strings.Builder
	c.Stdout, c.Stderr = &stdout, &stderr
	if err := c.Start(); err != nil {
		t.Fatal(err)
	}
	time.Sleep(500 * time.Millisecond)
	if err := c.Process.Signal(os.Interrupt); err != nil {
		t.Fatal(err)
	}
	err := c.Wait()
	if s := stderr.String(); err != nil || stdout.String() != "hello" || !strings.HasPrefix(s, "stream server start\n") ||
		!strings.HasSuffix(s, "stream server stop\n") || !strings.Contains(s, "          5 B") || strings.Count(s, "\n") < 5 {
		t.Errorf("%v %q\n%s", err, stdout.String(), s)
	}
}

// 端末から切り離しても中継を続け、SIGTERM で終わる。
func TestDaemon(t *testing.T) {
	dir := t.TempDir()
	if err := os.WriteFile(dir+"/in", []byte("hello"), 0o666); err != nil {
		t.Fatal(err)
	}
	c := child("--daemon", "-in", "in", "-out", "out", "-t", "3", "-fl", "trace")
	c.Dir = dir
	b, err := c.CombinedOutput()
	if err != nil {
		t.Fatalf("%v %s", err, b)
	}
	_, s, _ := strings.Cut(string(b), "process ")
	pid := 0
	for _, r := range s {
		if r < '0' || r > '9' {
			break
		}
		pid = pid*10 + int(r-'0')
	}
	if pid < 2 {
		t.Fatalf("%s", b)
	}
	p, err := os.FindProcess(pid)
	if err != nil {
		t.Fatal(err)
	}
	wait := func(what string, f func() bool) {
		t.Helper()
		for end := time.Now().Add(10 * time.Second); !f(); time.Sleep(10 * time.Millisecond) {
			if time.Now().After(end) {
				_ = p.Kill()
				t.Fatalf("待っても成り立ちません: %s", what)
			}
		}
	}
	wait("中継", func() bool { b, _ := os.ReadFile(dir + "/out"); return string(b) == "hello" })
	if err := p.Signal(syscall.SIGTERM); err != nil {
		t.Fatal(err)
	}
	wait("終わり", func() bool {
		logs, _ := filepath.Glob(dir + "/str2str_*.log")
		if len(logs) != 1 {
			return false
		}
		b, _ := os.ReadFile(logs[0])
		return strings.HasSuffix(string(b), "stream server stop\n")
	})
}
