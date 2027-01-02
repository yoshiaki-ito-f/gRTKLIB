package main

import (
	"os"
	"strings"
	"testing"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/binex/binextest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/enginetest"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

func TestParse(t *testing.T) {
	f, err := parse(strings.Fields("-s -p 2950 -m 2951 -d /dev/x -o a.conf -w pw -r 2 -t 3 -opkf 1 -sta S1 -ignsync -rst 2026/8/5 1:2:3"))
	if err != nil {
		t.Fatal(err)
	}
	want := flags{start: true, ignoreSync: true, port: 2950, monitor: 2951, stat: 2, trace: 3, filter: 1, device: "/dev/x", config: "a.conf",
		station: "S1", password: "pw", setPassword: true, when: gtime.Date(2026, 8, 5, 1, 2, 3)}
	if f != want {
		t.Errorf("%+v", f)
	}
	if f, err = parse(nil); err != nil || f.config != "rtkrcv.conf" || f.device != "/dev/tty" || f.setPassword {
		t.Errorf("%+v %v", f, err)
	}
}

func TestRunMessages(t *testing.T) {
	for args, want := range map[string]string{
		"-h":               "usage: rtkrcv",
		"-ver":             version,
		"-q":               "error: invalid argument",
		"a.conf":           "error: invalid argument (-h for help): a.conf",
		"-p x":             "error: invalid argument",
		"-p 70000":         "error: invalid port number: 70000",
		"-rst 2026/8/5":    "error: -rst needs a date and a time",
		"-rst a b":         "error: -rst: invalid date or time",
		"-o /no/file.conf": "error: cannot open configuration file: open /no/file.conf",
	} {
		var stdout, stderr strings.Builder
		code := run(strings.Fields(args), &stdout, &stderr)
		if ok := args == "-h" || args == "-ver"; (code == 0) != ok || !strings.Contains(stdout.String()+stderr.String(), want) {
			t.Errorf("%q: 終了コード %d: %s%s", args, code, stdout.String(), stderr.String())
		}
	}
}

// 設定のファイルから始めて、記録の最後まで処理する。航法データの保存ファイルは作らない。
func TestVirtual(t *testing.T) {
	t.Chdir(t.TempDir())
	var b []byte
	for _, e := range enginetest.Constellation().Eph[:3] {
		if e.Sat.System() == gnss.GPS {
			b = append(b, binextest.GPS(&e)...)
		}
	}
	if err := os.WriteFile("r.bnx", b, 0o666); err != nil {
		t.Fatal(err)
	}
	conf := "pos1-posmode=single\npos1-navsys=1\ninpstr1-type=file\ninpstr1-format=binex\ninpstr1-path=r.bnx\noutstr1-type=file\noutstr1-path=o.pos\n"
	if err := os.WriteFile("rtkrcv.conf", []byte(conf), 0o666); err != nil {
		t.Fatal(err)
	}
	var stdout, stderr strings.Builder
	began := time.Now()
	if code := run([]string{"-virtual"}, &stdout, &stderr); code != 0 || time.Since(began) > 10*time.Second {
		t.Fatalf("終了コード %d: %s", code, stderr.String())
	}
	if p, err := os.ReadFile("o.pos"); err != nil || len(p) == 0 {
		t.Error(string(p), err)
	}
	if _, err := os.Stat(navFile); err == nil {
		t.Error("航法データの保存ファイルを作りました")
	}
	if err := os.Remove("r.bnx"); err != nil {
		t.Fatal(err)
	}
	if code := run([]string{"-virtual"}, &stdout, &stderr); code != 1 || !strings.Contains(stderr.String(), "r.bnx") {
		t.Errorf("終了コード %d: %s", code, stderr.String())
	}
}
