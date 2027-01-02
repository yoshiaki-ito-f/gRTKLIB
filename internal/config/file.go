package config

import (
	"bufio"
	"errors"
	"fmt"
	"io"
	"os"
	"strings"
	"unicode/utf8"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
)

// Warning は、処理を続けられる設定の誤り。
type Warning struct {
	File string
	Line int
	Msg  string
}

func (w Warning) String() string {
	if w.Line == 0 {
		return w.Msg
	}
	return fmt.Sprintf("%s:%d: %s", w.File, w.Line, w.Msg)
}

// Default は、設定ファイルに書かれなかった項目の値を返す。
func Default() *Config {
	c := new(Config)
	c.reset(func(*Item) bool { return true })
	return c
}

// DefaultNoFile は、-k で設定ファイルを渡さなかった rnx2rtkp の既定値を返す。
func DefaultNoFile() *Config {
	c := Default()
	for _, it := range Items() {
		if it.NoK != nil {
			c.mustSet(it, *it.NoK)
		}
	}
	return c
}

// ResetCommon は、rnx2rtkp と共通の項目を既定値に戻す。rtkrcv が設定を読み直す前に
// 呼ぶ。rtkrcv 固有の項目は MALIB と同じく前の値を残す。
func (c *Config) ResetCommon() {
	c.reset(func(it *Item) bool { return !it.rtkrcvOnly() })
}

func (c *Config) reset(use func(*Item) bool) {
	for _, it := range Items() {
		if use(it) {
			if it.Kind == "snr_table" {
				loadTable().field(c, it).SetZero()
			}
			c.mustSet(it, it.Default)
		}
	}
}

func (c *Config) mustSet(it *Item, s string) {
	if err := c.set(it, s); err != nil {
		panic(fmt.Sprintf("config: invalid default for %s: %q: %v", it.Name, s, err))
	}
}

// exOnly は RTKLIB EX だけにある項目。取り込むまでは「未対応」と知らせる。
var exOnly = map[string]bool{
	"pos1-snrmask_L6": true, "pos2-arfilter": true, "pos2-minfixsats": true,
	"pos2-minholdsats": true, "pos2-mindropsats": true, "pos2-arthresmin": true,
	"pos2-arthresmax": true, "pos2-varholdamb": true, "pos2-gainholdamb": true,
	"pos2-dopthres": true, "pos2-rejphase": true, "pos2-rejcode": true,
	"pos2-syncsol": true, "stats-errsnr": true, "stats-snrmax": true,
	"stats-errrcv": true, "stats-eratio5": true, "stats-eratio6": true,
	"inpstr1-rcvopt": true, "inpstr2-rcvopt": true, "inpstr3-rcvopt": true,
	"file-geexefile": true,
}

// Read は r の設定を c に上書きする。file は知らせに使う名前。
//
// 書式の誤りは Warning として返し、読み続ける。error を返すのは、読めないとき、
// 文字列が長すぎるとき、文字コードが UTF-8 でないときで、c は変えない。
func (c *Config) Read(r io.Reader, file string, cmd Command) (warns []Warning, err error) {
	n := *c
	sc := bufio.NewScanner(r)
	sc.Buffer(nil, 1<<20)
	line := 0
	warn := func(format string, a ...any) {
		warns = append(warns, Warning{file, line, fmt.Sprintf(format, a...)})
	}
	for sc.Scan() {
		line++
		text := sc.Text()
		if line == 1 {
			text = strings.TrimPrefix(text, "\ufeff")
		}
		text, _, _ = strings.Cut(text, "#")
		text = trimRight(text)
		if text == "" {
			continue
		}
		if !utf8.ValidString(text) {
			return warns, fmt.Errorf("%s:%d: invalid UTF-8", file, line)
		}
		name, value, ok := strings.Cut(text, "=")
		name = trimRight(name)
		if !ok {
			warn("not in the form \"item = value\": %q", name)
			continue
		}
		it, ok := Lookup(name)
		if !ok {
			if exOnly[name] {
				warn("%s is not supported (RTKLIB EX option)", name)
			} else {
				warn("unknown option %q", name)
			}
			continue
		}
		if cmd == Rnx2rtkp && it.rtkrcvOnly() {
			continue // 同じ設定ファイルを rtkrcv と共用できるよう、黙って飛ばす
		}
		if e := n.set(it, value); errors.Is(e, ErrTooLong) {
			return warns, fmt.Errorf("%s:%d: %s: %w", file, line, name, e)
		} else if e != nil {
			warn("%s: %v", name, e)
		}
	}
	if err := sc.Err(); err != nil {
		return warns, fmt.Errorf("%s:%d: %w", file, line+1, err)
	}
	*c = n
	return warns, nil
}

func trimRight(s string) string { return strings.TrimRight(s, " \t\r\v\f") }

// Load は、既定値に設定ファイル path を重ねた設定を返す。
func Load(path string, cmd Command) (*Config, []Warning, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, nil, fmt.Errorf("cannot open configuration file: %w", err)
	}
	defer f.Close()
	c := Default()
	w, err := c.Read(f, path, cmd)
	if err != nil {
		return nil, w, err
	}
	return c, w, nil
}

// Write は c を設定ファイルの書式で書く。rnx2rtkp では rtkrcv 固有の項目を省く。
func (c *Config) Write(w io.Writer, comment string, cmd Command) error {
	b := bufio.NewWriter(w)
	if comment != "" {
		fmt.Fprintf(b, "# %s\n\n", comment)
	}
	for _, it := range Items() {
		if cmd == Rnx2rtkp && it.rtkrcvOnly() {
			continue
		}
		for _, v := range c.format(it) {
			head := fmt.Sprintf("%-18s =%s", it.Name, v)
			if note := it.comment(); note != "" {
				fmt.Fprintf(b, "%-30s # (%s)\n", head, note)
			} else {
				fmt.Fprintln(b, trimRight(head))
			}
		}
	}
	return b.Flush()
}

func (it *Item) comment() string {
	list := it.Enum
	if list == nil {
		list = it.Bits
	}
	if list == nil {
		return it.Unit
	}
	f := make([]string, len(list))
	for i, e := range list {
		f[i] = fmt.Sprintf("%d:%s", e.Value, e.Name)
	}
	if it.Bits != nil {
		return strings.Join(f, "+")
	}
	return strings.Join(f, ",")
}

// Check は、まだ対応していない値が選ばれていないかを、処理の前に調べる。
// 誤りはまとめて返す。
//
// INS 統合だけで使う数値の項目は、INS を選ばない限り MALIB でも計算に影響しないので
// 調べない。INS を選ぶ値(pos1-dynamics=ins)のほうを誤りにする。
func (c *Config) Check(cmd Command) error {
	var errs []error
	for _, it := range Items() {
		if it.Kind != "enum" {
			continue
		}
		if it.rtkrcvOnly() && (cmd == Rnx2rtkp || !c.usesStream(it)) {
			continue
		}
		n := c.format(it)[0]
		for _, e := range it.Enum {
			if e.Name == n && e.Scope != scopeRequired {
				what := "not supported yet"
				if e.Scope == scopeUnsupported {
					what = "unsupported format"
				}
				errs = append(errs, fmt.Errorf("%s=%s: %s", it.Name, n, what))
			}
		}
	}
	return errors.Join(errs...)
}

// usesStream は、it がストリームの項目なら、そのストリームを使うかどうかを返す。
func (c *Config) usesStream(it *Item) bool {
	base, attr, _ := strings.Cut(it.Name, "-")
	if attr == "type" || len(base) != 7 {
		return true
	}
	i := int(base[6] - '1')
	switch base[:6] {
	case "inpstr":
		return c.Server.Input[i].Type != StreamOff
	case "outstr":
		return c.Server.Output[i].Type != StreamOff
	case "logstr":
		return c.Server.Log[i].Type != StreamOff
	}
	return true
}

// Separator は解の欄の区切り文字を返す。空なら空白1個、"\t" ならタブ。
func (o *Output) Separator() string {
	switch o.Sep {
	case "":
		return " "
	case `\t`:
		return "\t"
	}
	return o.Sep
}

// GeoidModel は、使うジオイドモデルとそのファイルを返す。
func (c *Config) GeoidModel() (coord.GeoidModel, string) { return c.Output.Geoid, c.Files.Geoid }
