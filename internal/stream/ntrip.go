package stream

import (
	"bufio"
	"bytes"
	"context"
	"encoding/base64"
	"errors"
	"fmt"
	"net"
	"net/textproto"
	"strings"
	"time"
)

const (
	agent       = "NTRIP gRTKLIB/0.1.0"
	maxResponse = 32768 // 応答の見出しの長さの上限
	requestTime = 10 * time.Second
	casterPort  = "2101"
	sourcePort  = "80"
)

func basicAuth(user, password string) string {
	return "Basic " + base64.StdEncoding.EncodeToString([]byte(user+":"+password))
}

// openNTRIP は、NTRIP キャスターにつなぐ。source なら、データを送る側になる。
func openNTRIP(path string, mode Mode, o Options, source bool) (port, error) {
	a := parseAddress(path)
	if a.host == "" || a.mount == "" {
		return nil, fmt.Errorf("address must be [user:password@]host[:port]/mountpoint: %q", path)
	}
	if strings.ContainsAny(a.mount+a.password+a.text, "\r\n") {
		return nil, errors.New("address must not contain line breaks")
	}
	if a.port == "" {
		if a.port = casterPort; source {
			a.port = sourcePort
		}
	}
	if err := checkPort(a.port, path); err != nil {
		return nil, err
	}
	addr := net.JoinHostPort(a.host, a.port)
	url := ""
	if o.Proxy != "" {
		url, addr = "http://"+addr, o.Proxy
	}
	var request, ok string
	if source {
		request = "SOURCE " + a.password + " " + a.mount + "\r\nSource-Agent: " + agent + "\r\nSTR: " + a.text + "\r\n\r\n"
		ok = "OK\r\n"
	} else {
		request = "GET " + url + "/" + a.mount + " HTTP/1.0\r\nUser-Agent: " + agent + "\r\n"
		if a.user == "" {
			request += "Accept: */*\r\nConnection: close\r\n\r\n"
		} else {
			request += "Authorization: " + basicAuth(a.user, a.password) + "\r\n\r\n"
		}
		ok = "ICY 200 OK\r\n"
	}
	c := &client{reconnect: o.Reconnect, name: a.host + "/" + a.mount}
	if mode == Read {
		c.timeout = o.Timeout
	}
	c.connect = func(ctx context.Context) (conn, []byte, error) {
		k, err := dial(ctx, addr)
		if err != nil {
			return nil, nil, err
		}
		stop := context.AfterFunc(ctx, func() { k.Close() })
		defer stop()
		_ = k.SetDeadline(time.Now().Add(requestTime))
		rest, err := handshake(k, request, ok)
		if err != nil {
			k.Close()
			return nil, nil, err
		}
		_ = k.SetDeadline(time.Time{})
		return k, rest, nil
	}
	return c.start(mode, nil), nil
}

// handshake は、要求を送って応答を読み、応答の後に届いたデータを返す。
func handshake(k net.Conn, request, ok string) (rest []byte, err error) {
	if _, err := k.Write([]byte(request)); err != nil {
		return nil, errors.New("disconnected")
	}
	var got []byte
	buf := make([]byte, 4096)
	for len(got) < maxResponse {
		n, err := k.Read(buf)
		got = append(got, buf[:n]...)
		if i := bytes.Index(got, []byte(ok)); i >= 0 {
			return got[i+len(ok):], nil
		}
		line, _, full := bytes.Cut(got, []byte("\r\n"))
		if full || err != nil {
			switch {
			case bytes.Contains(got, []byte("SOURCETABLE 200 OK")):
				return nil, errors.New("no mountp. reconnect...")
			case len(line) > 0:
				return nil, fmt.Errorf("%.128s", line)
			}
		}
		if err != nil {
			return nil, errors.New("disconnected")
		}
	}
	return nil, errors.New("response overflow")
}

// openCaster は、NTRIP キャスターを開く。要求の正しい相手だけに、データを送る。
func openCaster(path string, mode Mode) (port, error) {
	a := parseAddress(path)
	if a.mount == "" {
		return nil, fmt.Errorf("address must be [user:password@]:[port]/mountpoint: %q", path)
	}
	p := a.port
	if p == "" {
		p = casterPort
	}
	s, err := openServer(":"+p, mode, func(c net.Conn) bool {
		_ = c.SetDeadline(time.Now().Add(requestTime))
		defer c.SetDeadline(time.Time{})
		b, ok := a.respond(c)
		_, err := c.Write(b)
		return ok && err == nil
	})
	if err != nil {
		return nil, err
	}
	return s, nil
}

// respond は、受け取り側の要求を読んで、応答を返す。受け付けるなら ok が true になる。
func (a *address) respond(c net.Conn) (response []byte, ok bool) {
	r := textproto.NewReader(bufio.NewReaderSize(&limited{c, maxResponse}, 1024))
	line, err := r.ReadLine()
	if err != nil {
		return nil, false
	}
	w := strings.Fields(line)
	if len(w) != 3 || w[0] != "GET" || w[2] != "HTTP/1.0" && w[2] != "HTTP/1.1" {
		return nil, false
	}
	h, err := r.ReadMIMEHeader()
	if err != nil || h.Get("User-Agent") == "" {
		return nil, false
	}
	v2 := strings.HasPrefix(h.Get("Ntrip-Version"), "Ntrip/2")
	_, mount, _ := strings.Cut(w[1], "/")
	server := "Server: " + agent + "\r\nDate: " + time.Now().UTC().Format("Mon, 02 Jan 2006 15:04:05 GMT") + "\r\n"
	table := func() []byte {
		body := "STR;" + a.mount + ";" + a.text + "\r\nENDSOURCETABLE\r\n"
		head, kind := "SOURCETABLE 200 OK\r\n", "text/plain"
		if v2 {
			head, kind = "HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\n", "gnss/sourcetable"
		}
		return fmt.Appendf(nil, "%s%sConnection: close\r\nContent-Type: %s\r\nContent-Length: %d\r\n\r\n%s", head, server, kind, len(body), body)
	}
	failed := func(status, text string) []byte {
		return fmt.Appendf(nil, "HTTP/1.1 %s\r\nNtrip-Version: Ntrip/2.0\r\n%sContent-Type: text/html\r\nConnection: close\r\n\r\n%s\r\n", status, server, text)
	}
	switch {
	case mount == "":
		return table(), false
	case mount != a.mount:
		if v2 {
			return failed("404 Not Found", "Mountpoint of request not found"), false
		}
		return table(), false
	case a.password != "" && h.Get("Authorization") != basicAuth(a.user, a.password):
		if v2 {
			return failed("401 Unauthorized", "No or wrong authorization"), false
		}
		return []byte("HTTP/1.0 401 Unauthorized\r\n"), false
	}
	if v2 {
		return []byte("HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\n" + server +
			"Cache-Control: no-store, no-cache, max-age=0\r\nPragma: no-cache\r\nConnection: close\r\nContent-Type: gnss/data\r\n\r\n"), true
	}
	return []byte("ICY 200 OK\r\n"), true
}

// limited は、読む量の上限を決める。
type limited struct {
	c    net.Conn
	left int
}

func (l *limited) Read(b []byte) (int, error) {
	if l.left <= 0 {
		return 0, errors.New("request too long")
	}
	n, err := l.c.Read(b[:min(len(b), l.left)])
	l.left -= n
	return n, err
}
