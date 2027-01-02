package eventlog

import (
	"bytes"
	"strings"
	"testing"
)

func TestLog(t *testing.T) {
	var b bytes.Buffer
	l := New(&b, Warning)
	for i := range logSize + 5 {
		l.Printf(Warning, "t", "%d", i)
	}
	l.Printf(Info, "t", "x")
	all, next := l.Since(0)
	if next != logSize+5 || all[len(all)-1] != "t warning: 1004" || len(all) > logSize || strings.Contains(b.String(), "x") {
		t.Errorf("%d %d %s", len(all), next, all[len(all)-1])
	}
	if more, _ := l.Since(next); len(more) != 0 || l.End() != next {
		t.Error(more)
	}
}
