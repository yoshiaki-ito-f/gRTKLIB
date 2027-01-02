package console

import (
	"fmt"
	"io"
	"os"
	"strings"
	"sync"
	"time"
)

const (
	maxLine    = 4096 // 1行の長さの上限
	maxHistory = 256
)

// 制御文字と、telnet の制御の値(RFC 854、857、858)。
const (
	ctrlC = 3
	ctrlD = 4
	bs    = 8
	esc   = 27
	del   = 127

	telnetEcho = 1
	telnetSGA  = 3
	telnetIP   = 244
	telnetBRK  = 243
	telnetEC   = 247
	telnetEL   = 248
	telnetSB   = 250
	telnetSE   = 240
	telnetWILL = 251
	telnetWONT = 252
	telnetDO   = 253
	telnetDONT = 254
	telnetIAC  = 255
)

// terminal は、1文字ずつ受け取る端末。行の編集と履歴を持つ。端末(tty)か telnet の接続を使う。
type terminal struct {
	rw     io.ReadWriteCloser
	remote bool // telnet
	input  chan byte
	closed chan struct{}
	once   sync.Once

	seq     []byte // 受け取っている途中の制御の列
	line    []byte
	cur     int
	blind   bool // 入力を * で表示する
	brk     bool // 中断の入力があった
	lastCR  bool
	history []string // 新しい順
	at      int

	log *os.File
	err error
}

func newTerminal(rw io.ReadWriteCloser, remote bool) *terminal {
	t := &terminal{rw: rw, remote: remote, input: make(chan byte, 256), closed: make(chan struct{})}
	go func() {
		defer close(t.input)
		buf := make([]byte, 256)
		for {
			n, err := rw.Read(buf)
			for _, c := range buf[:n] {
				select {
				case t.input <- c:
				case <-t.closed:
					return
				}
			}
			if err != nil {
				return
			}
		}
	}()
	if remote {
		t.raw([]byte{telnetIAC, telnetWILL, telnetSGA, telnetIAC, telnetWILL, telnetEcho})
	}
	return t
}

func (t *terminal) close() {
	t.once.Do(func() {
		close(t.closed)
		t.rw.Close()
	})
}

func (t *terminal) closeLog() {
	if t.log != nil {
		t.log.Close()
		t.log = nil
	}
}

func (t *terminal) raw(b []byte) {
	if t.err == nil {
		_, t.err = t.rw.Write(b)
	}
}

// Write は、改行を CR と LF に直して書く。
func (t *terminal) Write(b []byte) (int, error) {
	out := []byte(strings.ReplaceAll(string(b), "\n", "\r\n"))
	if t.log != nil {
		_, _ = t.log.Write(out)
	}
	t.raw(out)
	return len(b), t.err
}

func (t *terminal) printf(format string, a ...any) { fmt.Fprintf(t, format, a...) }

// key は1バイトを処理する。行の終わりなら eol、telnet の空の行での Ctrl-D なら eof を返す。
func (t *terminal) key(c byte) (eol, eof bool) {
	cr := t.lastCR
	t.lastCR = false
	switch {
	case len(t.seq) > 0:
		t.seq = append(t.seq, c)
		if t.seq[0] == telnetIAC {
			t.telnet()
		} else {
			t.escape()
		}
	case t.remote && c == telnetIAC, c == esc:
		t.seq = append(t.seq, c)
	case c == bs, c == del:
		t.erase()
	case c == ctrlC:
		t.brk = true
		t.printf("^C\n")
	case c == ctrlD: // 手元の端末は1つだけなので、終わらせない
		return false, t.remote && len(t.line) == 0
	case c == '\r':
		t.lastCR = true // 続く LF か NUL は読み飛ばす
		return true, false
	case c == '\n':
		return !cr, false
	case c >= 0x20 && len(t.line) < maxLine:
		t.insert(c)
	}
	return false, false
}

// telnet は、telnet の制御の列がそろえば処理する。
func (t *terminal) telnet() {
	s := t.seq
	if len(s) < 2 {
		return
	}
	switch op := s[1]; op {
	case telnetSB: // 細かい交渉は使わないので、終わりまで読み飛ばす
		if len(s) < 4 || s[len(s)-2] != telnetIAC || s[len(s)-1] != telnetSE {
			if len(s) > maxLine {
				t.seq = nil
			}
			return
		}
	case telnetWILL, telnetWONT, telnetDO, telnetDONT:
		if len(s) < 3 {
			return
		}
		ours := s[2] == telnetEcho || s[2] == telnetSGA
		switch {
		case op == telnetDO && !ours:
			t.raw([]byte{telnetIAC, telnetWONT, s[2]})
		case op == telnetWILL && s[2] != telnetSGA:
			t.raw([]byte{telnetIAC, telnetDONT, s[2]})
		case op == telnetWILL:
			t.raw([]byte{telnetIAC, telnetDO, s[2]})
		}
	case telnetBRK, telnetIP:
		t.brk = true
	case telnetEC:
		t.erase()
	case telnetEL:
		t.clear()
	}
	t.seq = nil
}

// escape は、矢印の列がそろえば処理する。
func (t *terminal) escape() {
	if len(t.seq) < 3 {
		return
	}
	if k := t.seq[1]; k == '[' || k == 'O' {
		switch t.seq[2] {
		case 'A':
			if t.at < len(t.history) && !t.blind {
				t.recall(t.history[t.at])
				t.at++
			}
		case 'B':
			if t.at--; t.at > 0 {
				t.recall(t.history[t.at-1])
			} else {
				t.at = 0
				t.clear()
			}
		case 'C':
			if t.cur < len(t.line) {
				t.raw(t.shown(t.line[t.cur : t.cur+1]))
				t.cur++
			}
		case 'D':
			if t.cur > 0 {
				t.cur--
				t.raw([]byte{bs})
			}
		}
	}
	t.seq = nil
}

func (t *terminal) shown(b []byte) []byte {
	if t.blind {
		return []byte(strings.Repeat("*", len(b)))
	}
	return b
}

// refresh は、カーソルから後ろを書き直して、カーソルを戻す。
func (t *terminal) refresh() {
	tail := t.line[t.cur:]
	t.raw(append(append([]byte{}, t.shown(tail)...), ' '))
	t.raw([]byte(strings.Repeat("\b", len(tail)+1)))
}

func (t *terminal) insert(c byte) {
	t.line = append(t.line, 0)
	copy(t.line[t.cur+1:], t.line[t.cur:])
	t.line[t.cur] = c
	t.raw(t.shown([]byte{c}))
	if t.cur++; t.cur < len(t.line) {
		t.refresh()
	}
}

func (t *terminal) erase() {
	if t.cur == 0 {
		return
	}
	t.cur--
	t.line = append(t.line[:t.cur], t.line[t.cur+1:]...)
	t.raw([]byte{bs})
	t.refresh()
}

func (t *terminal) clear() {
	n := len(t.line)
	t.raw([]byte(strings.Repeat("\b", t.cur) + strings.Repeat(" ", n) + strings.Repeat("\b", n)))
	t.line, t.cur = t.line[:0], 0
}

func (t *terminal) recall(s string) {
	t.clear()
	for _, c := range []byte(s) {
		t.insert(c)
	}
}

// readLine は1行を読む。接続が切れるか、空の行で Ctrl-D が押されたら ok は false、Ctrl-C なら brk が
// true になる。
func (t *terminal) readLine() (s string, ok bool) {
	t.line, t.cur, t.at, t.brk = t.line[:0], 0, 0, false
	for c := range t.input {
		eol, eof := t.key(c)
		switch {
		case eof || t.err != nil:
			return "", false
		case t.brk:
			return "", true
		case eol:
			s = string(t.line)
			if t.log != nil {
				_, _ = t.log.Write(t.shown(t.line))
			}
			t.printf("\n")
			if s != "" && !t.blind {
				t.history = append([]string{s}, t.history[:min(len(t.history), maxHistory-1)]...)
			}
			return s, true
		}
	}
	return "", false
}

// wait は、d の間、中断の入力が無ければ true を返す。
func (t *terminal) wait(d time.Duration) bool {
	t.brk = false
	timer := time.NewTimer(d)
	defer timer.Stop()
	for {
		select {
		case c, ok := <-t.input:
			if !ok {
				return false
			}
			if t.line = t.line[:0]; c == ctrlC || len(t.seq) > 0 || c == esc || t.remote && c == telnetIAC {
				t.cur = 0
				t.key(c)
			}
			if t.brk || t.err != nil {
				return false
			}
		case <-timer.C:
			return t.err == nil
		}
	}
}
