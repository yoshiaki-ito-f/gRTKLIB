// Package eventlog は、処理中の知らせを残す。rtkrcv と str2str が使う。
package eventlog

import (
	"fmt"
	"io"
	"sync"
)

// logSize は、残しておく知らせの数。
const logSize = 1000

// Level は、知らせの重さ。値は、記録するときの詳しさの指定と比べる。
type Level int

const (
	Error Level = iota + 1
	Warning
	Info
)

func (l Level) String() string { return [...]string{"", "error", "warning", "info"}[l] }

// Log は、処理中の知らせを、新しいものから一定の数だけ残す。複数の goroutine から使える。
type Log struct {
	mu    sync.Mutex
	lines []string // 残しているもの。古い順
	first int      // lines[0] の通し番号
	trace io.Writer
	level Level
}

// New は Log を作る。trace が nil でなければ、level 以下の重さの知らせを trace にも書く。
func New(trace io.Writer, level Level) *Log { return &Log{trace: trace, level: level} }

// Printf は、時刻 when の知らせを1つ加える。
func (l *Log) Printf(level Level, when, format string, a ...any) {
	s := when + " " + level.String() + ": " + fmt.Sprintf(format, a...)
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.trace != nil && level <= l.level {
		fmt.Fprintln(l.trace, s)
	}
	if level > Warning {
		return
	}
	if len(l.lines) >= logSize {
		n := copy(l.lines, l.lines[logSize/10:])
		l.lines = l.lines[:n]
		l.first += logSize / 10
	}
	l.lines = append(l.lines, s)
}

// Since は、通し番号 n からの誤りと警告と、次に渡す番号を返す。
func (l *Log) Since(n int) ([]string, int) {
	l.mu.Lock()
	defer l.mu.Unlock()
	end := l.first + len(l.lines)
	return append([]string(nil), l.lines[min(max(n-l.first, 0), len(l.lines)):]...), end
}

// End は、次に加える知らせの通し番号を返す。
func (l *Log) End() int {
	l.mu.Lock()
	defer l.mu.Unlock()
	return l.first + len(l.lines)
}
