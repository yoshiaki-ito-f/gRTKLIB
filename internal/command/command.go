// Package command は、受信機への命令のファイルを読む。
package command

import (
	"os"
	"strconv"
	"strings"
)

// File は、受信機への命令のファイルの内容。@ で始まる行で、始めの命令、終わりの命令、定期の
// 命令に分かれる。
type File struct {
	Start, Stop string
	Periodic    []Periodic
}

// Periodic は、定期の命令。
type Periodic struct {
	Text   string
	Period int64 // ms
	Next   int64 // 次に送る時刻。呼び出し側が使う
}

// Read は、命令のファイルを読む。
func Read(path string) (c File, err error) {
	b, err := os.ReadFile(path)
	if err != nil {
		return c, err
	}
	var part [3]strings.Builder
	i := 0
	for line := range strings.Lines(string(b)) {
		if line[0] == '@' {
			i++
		} else if i < len(part) {
			part[i].WriteString(line)
		}
	}
	c.Start, c.Stop = part[0].String(), part[1].String()
	for line := range strings.Lines(part[2].String()) {
		p := Periodic{Text: strings.TrimRight(line, "\r\n"), Period: 1000}
		if j := strings.LastIndexByte(p.Text, '#'); j >= 0 { // 「命令 # 間隔(ms)」
			if f := strings.Fields(p.Text[j+1:]); len(f) > 0 {
				if n, err := strconv.Atoi(f[0]); err == nil && n > 0 {
					p.Period = int64(n)
				}
			}
			p.Text = p.Text[:j]
		}
		if p.Text = strings.TrimRight(p.Text, " "); p.Text != "" {
			c.Periodic = append(c.Periodic, p)
		}
	}
	return c, nil
}
