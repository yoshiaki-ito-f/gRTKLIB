// Package paths は、ファイル名に書いた日付の記号(%Y など)と * を、実際の名前に直す。
package paths

import (
	"fmt"
	"math"
	"os"
	"path/filepath"
	"slices"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// Replace は、パスの中の %Y などを時刻 t で置き換える。
func Replace(path string, t gtime.Time) string {
	if !strings.Contains(path, "%") || t.IsZero() {
		return path
	}
	c := t.Calendar()
	week, tow := t.GPS()
	day := gtime.Date(c.Year, c.Month, c.Day, 0, 0, 0)
	doy := int(day.Sub(gtime.Date(c.Year, 1, 1, 0, 0, 0))/86400) + 1
	two := func(v int) string { return fmt.Sprintf("%02d", v) }
	return strings.NewReplacer( // 先に書いたものほど優先する
		"%ha", two(c.Hour/3*3), "%hb", two(c.Hour/6*6), "%hc", two(c.Hour/12*12),
		"%Y", fmt.Sprintf("%04d", c.Year), "%y", two(c.Year%100), "%m", two(c.Month), "%d", two(c.Day),
		"%h", two(c.Hour), "%M", two(c.Min), "%S", two(int(c.Sec)),
		"%n", fmt.Sprintf("%03d", doy), "%W", fmt.Sprintf("%04d", week), "%D", fmt.Sprint(int(tow/86400)),
		"%H", string(rune('a'+c.Hour)), "%t", two(c.Min/15*15),
	).Replace(path)
}

// ReplacePeriod は、期間 start〜end の時刻で置き換えたパスを、重なりを除いて返す。
func ReplacePeriod(path string, start, end gtime.Time) []string {
	if !strings.Contains(path, "%") || start.IsZero() {
		return []string{path}
	}
	step := 86400.0
	switch {
	case strings.Contains(path, "%S"), strings.Contains(path, "%M"), strings.Contains(path, "%t"):
		step = 900
	case strings.Contains(path, "%h"), strings.Contains(path, "%H"):
		step = 3600
	}
	week, tow := start.GPS()
	var out []string
	for t := gtime.FromGPS(week, math.Floor(tow/step)*step); t.Sub(end) <= 0; t = t.Add(step) {
		if p := Replace(path, t); len(out) == 0 || out[len(out)-1] != p {
			out = append(out, p)
		}
	}
	return out
}

// Expand は、ファイル名の * に当てはまるファイルを名前の順に返す。大文字と小文字は
// 区別しない。* が無ければそのまま返す。
func Expand(path string) []string {
	dir, name := filepath.Split(path)
	if !strings.Contains(name, "*") {
		return []string{path}
	}
	at := dir
	if at == "" {
		at = "."
	}
	list, err := os.ReadDir(at)
	if err != nil {
		return nil
	}
	var out []string
	for _, f := range list {
		if n := f.Name(); n[0] != '.' && !f.IsDir() && match(strings.ToLower(n), strings.ToLower(name)) {
			out = append(out, dir+n)
		}
	}
	slices.Sort(out)
	return out
}

// match は、name が * を含む pattern に当てはまるかどうかを返す。
func match(name, pattern string) bool {
	parts := strings.Split(pattern, "*")
	last := len(parts) - 1
	if !strings.HasPrefix(name, parts[0]) {
		return false
	}
	name = name[len(parts[0]):]
	for _, p := range parts[1:last] {
		_, after, ok := strings.Cut(name, p)
		if !ok {
			return false
		}
		name = after
	}
	return strings.HasSuffix(name, parts[last])
}

// Extension は、小文字にした拡張子を返す。
func Extension(path string) string { return strings.ToLower(filepath.Ext(path)) }
