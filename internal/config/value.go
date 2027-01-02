package config

import (
	"errors"
	"fmt"
	"math"
	"reflect"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

// 値の誤り。warnOnly は、値は採るが知らせるもの。
type warnOnly struct{ msg string }

func (w warnOnly) Error() string { return w.msg }

// ErrTooLong は、文字列が MALIB の格納先に入らないことを示す。
var ErrTooLong = errors.New("string too long")

// Set は項目 name に、設定ファイルの書式の値 s を入れる。
// 値として読めなければ誤りを返し、元の値を保つ。
func (c *Config) Set(name, s string) error {
	it, ok := Lookup(name)
	if !ok {
		return fmt.Errorf("unknown option %q", name)
	}
	err := c.set(it, s)
	if _, ok := err.(warnOnly); ok {
		return nil
	}
	return err
}

func (c *Config) set(it *Item, s string) error {
	v := loadTable().field(c, it)
	switch p := v.Addr().Interface().(type) {
	case *SatOverrides:
		return parseOverrides(p, s, it)
	case *gnss.SNRMask:
		return parseList(p[:], s)
	case *[gnss.MaxBands][17]float64:
		return parseThreshold(p, s, it.each)
	}
	switch it.Kind {
	case "enum":
		n, err := it.enumValue(s)
		if err != nil {
			if _, ok := err.(warnOnly); !ok {
				return err
			}
		}
		if v.Kind() == reflect.Bool {
			v.SetBool(n != 0)
		} else {
			v.SetInt(int64(n))
		}
		return err
	case "string":
		return setString(v, it, s)
	}
	t := strings.TrimLeft(s, " \t")
	if it.Kind == "bitmask" && t == "off" {
		t = "0" // MALIB に付属の設定例がこう書いている。MALIB も 0 と読む
	}
	switch v.Kind() {
	case reflect.Float64:
		f, err := parseFloat(t)
		if err != nil {
			return err
		}
		if it.rad {
			f *= coord.Deg
		}
		v.SetFloat(f)
	case reflect.Int:
		n, err := strconv.ParseInt(t, 10, 32)
		if err != nil {
			return fmt.Errorf("not an integer: %q", s)
		}
		v.SetInt(n)
	case reflect.Uint16:
		n, err := strconv.ParseUint(t, 10, 16)
		if err != nil {
			return fmt.Errorf("not a non-negative integer: %q", s)
		}
		v.SetUint(n)
		for _, b := range it.Bits {
			n &^= uint64(b.Value)
		}
		if n != 0 {
			return warnOnly{fmt.Sprintf("undefined bit %d is set", n)}
		}
	default:
		panic("config: unsupported type: " + it.Name)
	}
	return nil
}

func setString(v reflect.Value, it *Item, s string) error {
	limit := it.MaxBytes
	var err error
	if it.Name == "pos2-maskobj" {
		// MALIB は長さを調べない(8文字以上で隣の設定を壊す)。Go版は4種類すべてを書ける4文字までとする。
		limit = 4
		if i := strings.IndexFunc(s, func(r rune) bool { return !strings.ContainsRune("STVX", r) }); i >= 0 {
			err = warnOnly{fmt.Sprintf("characters other than S, T, V and X: %q", s)}
		}
	}
	if limit > 0 && len(s) > limit {
		return fmt.Errorf("%w (%d bytes, limit %d bytes)", ErrTooLong, len(s), limit)
	}
	v.SetString(s)
	return err
}

// enumValue は名前または番号から値を求める。
func (it *Item) enumValue(s string) (int, error) {
	if s == "" {
		return it.Enum[0].Value, warnOnly{fmt.Sprintf("empty value, using %s", it.Enum[0].Name)}
	}
	for _, e := range it.Enum {
		if e.Name == s || strconv.Itoa(e.Value) == s {
			return e.Value, nil
		}
	}
	var names []string
	for _, e := range it.Enum {
		names = append(names, e.Name)
	}
	return 0, fmt.Errorf("invalid value %q (must be one of %s)", s, strings.Join(names, "、"))
}

func parseFloat(s string) (float64, error) {
	f, err := strconv.ParseFloat(s, 64)
	if err != nil || math.IsNaN(f) || math.IsInf(f, 0) {
		return 0, fmt.Errorf("not a number: %q", s)
	}
	return f, nil
}

// parseList はコンマ区切りの実数を読む。足りない分は 0 にする。
func parseList(dst []float64, s string) error {
	tmp := make([]float64, len(dst))
	var warn error
	if strings.TrimSpace(s) != "" {
		f := strings.Split(s, ",")
		if len(f) > len(dst) {
			warn = warnOnly{fmt.Sprintf("values after the first %d are ignored", len(dst))}
			f = f[:len(dst)]
		}
		for i, x := range f {
			v, err := parseFloat(strings.TrimSpace(x))
			if err != nil {
				return err
			}
			tmp[i] = v
		}
	}
	copy(dst, tmp)
	return warn
}

func parseOverrides(dst *SatOverrides, s string, it *Item) error {
	if len(s) > it.MaxBytes {
		return fmt.Errorf("%w (%d bytes, limit %d bytes)", ErrTooLong, len(s), it.MaxBytes)
	}
	*dst = SatOverrides{}
	var bad []string
	for _, f := range strings.Fields(s) {
		id, inc := strings.CutPrefix(f, "+")
		sat, err := gnss.ParseSat(id)
		switch {
		case err != nil:
			bad = append(bad, f)
		case inc:
			dst[sat] = gnss.Include
		default:
			dst[sat] = gnss.Exclude
		}
	}
	if bad != nil {
		return warnOnly{"skipped, not a satellite number: " + strings.Join(bad, " ")}
	}
	return nil
}

func formatOverrides(o *SatOverrides) string {
	var f []string
	for i, v := range o {
		switch v {
		case gnss.Exclude:
			f = append(f, gnss.Sat(i).String())
		case gnss.Include:
			f = append(f, "+"+gnss.Sat(i).String())
		}
	}
	return strings.Join(f, " ")
}

var thresholdSystem = map[string]gnss.System{
	"gps": gnss.GPS, "glo": gnss.GLONASS, "gal": gnss.Galileo, "qzs": gnss.QZSS, "bds": gnss.BeiDou,
}

// parseThreshold は「信号=値,値,…」を読む。空の値は何も変えない。
func parseThreshold(dst *[gnss.MaxBands][17]float64, s, sys string) error {
	if strings.TrimSpace(s) == "" {
		return nil
	}
	sig, list, ok := strings.Cut(s, "=")
	if !ok {
		return fmt.Errorf("not in the form \"signal=value,value,...\": %q", s)
	}
	i := gnss.WeightIndex(thresholdSystem[sys], gnss.ParseCode(strings.TrimSpace(sig)))
	if i < 0 {
		return fmt.Errorf("no threshold can be set for this signal: %q", sig)
	}
	return parseList(dst[i][:], list)
}

// format は項目の値を設定ファイルの書式で返す。1項目が複数行になることがある。
func (c *Config) format(it *Item) []string {
	v := loadTable().field(c, it)
	switch p := v.Addr().Interface().(type) {
	case *SatOverrides:
		return []string{formatOverrides(p)}
	case *gnss.SNRMask:
		return []string{joinFloats(p[:])}
	case *[gnss.MaxBands][17]float64:
		var lines []string
		for i := range p {
			if p[i] != [17]float64{} {
				sig := gnss.WeightSignal(thresholdSystem[it.each], i)
				lines = append(lines, sig.String()+"="+joinFloats(p[i][:]))
			}
		}
		if lines == nil {
			return []string{""}
		}
		return lines
	}
	switch v.Kind() {
	case reflect.String:
		return []string{v.String()}
	case reflect.Uint16:
		return []string{strconv.FormatUint(v.Uint(), 10)}
	case reflect.Float64:
		f := v.Float()
		if it.rad {
			f = coord.ToDeg(f)
		}
		return []string{formatFloat(f)}
	}
	n := 0
	if v.Kind() == reflect.Bool {
		if v.Bool() {
			n = 1
		}
	} else {
		n = int(v.Int())
	}
	for _, e := range it.Enum {
		if e.Value == n {
			return []string{e.Name}
		}
	}
	return []string{strconv.Itoa(n)}
}

// Get は項目 name の値を設定ファイルの書式で返す。
func (c *Config) Get(name string) (string, bool) {
	it, ok := Lookup(name)
	if !ok {
		return "", false
	}
	return strings.Join(c.format(it), " "), true
}

func joinFloats(a []float64) string {
	f := make([]string, len(a))
	for i, v := range a {
		f[i] = formatFloat(v)
	}
	return strings.Join(f, ",")
}

// formatFloat は C の "%.15g" と同じ書式にする。
func formatFloat(f float64) string {
	s := strconv.FormatFloat(f, 'g', 15, 64)
	mant, exp, ok := strings.Cut(s, "e")
	if strings.Contains(mant, ".") {
		mant = strings.TrimRight(strings.TrimRight(mant, "0"), ".")
	}
	if ok {
		return mant + "e" + exp
	}
	return mant
}
