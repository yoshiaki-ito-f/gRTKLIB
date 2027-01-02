package rtserver

import (
	"os"
	"strconv"
	"strings"
)

// commandFile は、受信機への命令のファイルの内容。@ で始まる行で、始めの命令、終わりの命令、定期の
// 命令に分かれる。
type commandFile struct {
	start, stop string
	periodic    []periodicCommand
}

type periodicCommand struct {
	text   string
	period int64 // ms
	next   int64 // 次に送る時刻
}

func readCommands(path string) (c commandFile, err error) {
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
	c.start, c.stop = part[0].String(), part[1].String()
	for line := range strings.Lines(part[2].String()) {
		p := periodicCommand{text: strings.TrimRight(line, "\r\n"), period: 1000}
		if j := strings.LastIndexByte(p.text, '#'); j >= 0 { // 「命令 # 間隔(ms)」
			if f := strings.Fields(p.text[j+1:]); len(f) > 0 {
				if n, err := strconv.Atoi(f[0]); err == nil && n > 0 {
					p.period = int64(n)
				}
			}
			p.text = p.text[:j]
		}
		if p.text = strings.TrimRight(p.text, " "); p.text != "" {
			c.periodic = append(c.periodic, p)
		}
	}
	return c, nil
}
