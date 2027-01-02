package command

import (
	"os"
	"path/filepath"
	"testing"
)

func TestReadCommands(t *testing.T) {
	path := filepath.Join(t.TempDir(), "x")
	if err := os.WriteFile(path, []byte("A\nB\n@\nC\n@\nD #5000\nE\n\n@x\nF\n"), 0o666); err != nil {
		t.Fatal(err)
	}
	c, err := Read(path)
	if err != nil || c.Start != "A\nB\n" || c.Stop != "C\n" || len(c.Periodic) != 2 || c.Periodic[0] != (Periodic{Text: "D", Period: 5000}) ||
		c.Periodic[1] != (Periodic{Text: "E", Period: 1000}) {
		t.Errorf("%+v %v", c, err)
	}
}

// 1行目が区切りでも、終わりの命令を始めに送らない。
func TestSeparatorFirst(t *testing.T) {
	path := filepath.Join(t.TempDir(), "x")
	if err := os.WriteFile(path, []byte("@\nSTOP\n"), 0o666); err != nil {
		t.Fatal(err)
	}
	if c, err := Read(path); err != nil || c.Start != "" || c.Stop != "STOP\n" {
		t.Errorf("%+v %v", c, err)
	}
}
