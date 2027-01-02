package stream

import (
	"fmt"
	"strconv"
	"strings"
)

// address は、[user[:password]@]host[:port][/mountpoint[:text]] を分けたもの。
type address struct {
	user, password, host, port, mount, text string
}

func parseAddress(path string) (a address) {
	if i := strings.LastIndexByte(path, '@'); i >= 0 {
		a.user, a.password, _ = strings.Cut(path[:i], ":")
		path = path[i+1:]
	}
	path, a.mount, _ = strings.Cut(path, "/")
	a.mount, a.text, _ = strings.Cut(a.mount, ":")
	a.host, a.port = path, ""
	if i := strings.LastIndexByte(path, ':'); i >= 0 && !strings.HasSuffix(path, "]") {
		a.host, a.port = path[:i], path[i+1:]
	}
	a.host = strings.Trim(a.host, "[]")
	return a
}

// HidePassword は、path のうち、NTRIP のパスワードを隠す。
func HidePassword(path string) string {
	at := strings.LastIndexByte(path, '@')
	if at < 0 {
		return path
	}
	user, _, ok := strings.Cut(path[:at], ":")
	if !ok {
		return path
	}
	return user + ":***" + path[at:]
}

// FileName は、ファイルのパスから、::T などの指定を除く。
func FileName(path string) string {
	name, _, _ := strings.Cut(path, "::")
	return name
}

// checkPort は、ポートの番号が正しいことを確かめる。
func checkPort(s, path string) error {
	if n, err := strconv.Atoi(s); err != nil || n < 0 || n > 65535 {
		return fmt.Errorf("invalid port number: %q", path)
	}
	return nil
}

// filePath は、path[::T][::+start][::xspeed][::S=swap][::P=4|8] を分けたもの。
type filePath struct {
	path    string
	tag     bool    // 時刻タグのファイル(.tag)を使う
	start   float64 // 再生を始める位置(s)
	speed   float64 // 再生の速さ
	swap    float64 // ファイルを切り替える間隔(時間)
	posSize int     // 時刻タグの、ファイル位置のバイト数
}

func parseFilePath(path string) (f filePath, err error) {
	parts := strings.Split(path, "::")
	f = filePath{path: parts[0], speed: 1, posSize: 4}
	for _, p := range parts[1:] {
		bad := func() error { return fmt.Errorf("invalid file option ::%s: %s", p, path) }
		if p == "" {
			return f, bad()
		}
		num := func(s string) (v float64) {
			if v, err = strconv.ParseFloat(s, 64); err != nil || !(v >= 0) {
				err = bad()
			}
			return v
		}
		switch {
		case p[0] == 'T':
			f.tag = true
		case p[0] == '+':
			f.start = num(p[1:])
		case p[0] == 'x':
			if f.speed = num(p[1:]); f.speed == 0 && err == nil {
				err = bad()
			}
		case strings.HasPrefix(p, "S="):
			f.swap = num(p[2:])
		case p == "P=4", p == "P=8":
			f.posSize = int(p[2] - '0')
		default:
			err = bad()
		}
		if err != nil {
			return f, err
		}
	}
	return f, nil
}
