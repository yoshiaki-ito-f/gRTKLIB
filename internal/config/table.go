package config

import (
	_ "embed"
	"encoding/json"
	"fmt"
	"reflect"
	"strings"
	"sync"
)

//go:embed options.json
var optionsJSON []byte

// Command は設定を読むプログラム。
type Command int

const (
	Rnx2rtkp Command = iota
	Rtkrcv
)

// 項目の値を扱う範囲。
const (
	scopeRequired    = "required"
	scopeUnsupported = "unsupported"
)

// Item は設定項目の定義。
type Item struct {
	Name     string
	Command  string // both または rtkrcv
	Section  string
	Kind     string
	Default  string
	NoK      *string `json:"default_rnx2rtkp_no_k"` // -k なしの rnx2rtkp の既定値
	Unit     string
	Enum     []EnumValue
	Bits     []EnumValue
	MaxBytes int `json:"max_bytes"`
	Scope    string

	index int
	each  string // 配列の要素の名前(snr_table の系の名前)
	rad   bool   // ファイルでは度、内部ではラジアン
}

// EnumValue は列挙値の番号と名前。
type EnumValue struct {
	Value int
	Name  string
	Scope string
}

// rtkrcvOnly は rtkrcv だけで使う項目かどうかを返す。
func (it *Item) rtkrcvOnly() bool { return it.Command == "rtkrcv" }

type table struct {
	items  []*Item
	byName map[string]*Item
	paths  [][]int // 項目ごとの、Config の中の位置
}

var loadTable = sync.OnceValue(func() *table {
	t, err := newTable(optionsJSON, reflect.TypeFor[Config]())
	if err != nil {
		panic("config: options.json and Config do not match: " + err.Error())
	}
	return t
})

func newTable(js []byte, typ reflect.Type) (*table, error) {
	var doc struct{ Options []*Item }
	if err := json.Unmarshal(js, &doc); err != nil {
		return nil, err
	}
	t := &table{items: doc.Options, byName: map[string]*Item{}}
	for i, it := range t.items {
		it.index = i
		t.byName[it.Name] = it
	}
	if len(t.byName) != len(t.items) {
		return nil, fmt.Errorf("duplicate option name")
	}
	t.paths = make([][]int, len(t.items))
	if err := t.bind(typ, nil, ""); err != nil {
		return nil, err
	}
	for i, p := range t.paths {
		if p == nil {
			return nil, fmt.Errorf("no field for %s", t.items[i].Name)
		}
	}
	return t, nil
}

// bind は typ の欄をたどり、項目と結び付ける。each は、外側の配列の要素の名前。
func (t *table) bind(typ reflect.Type, path []int, each string) error {
	for i := range typ.NumField() {
		f := typ.Field(i)
		p := append(path[:len(path):len(path)], i)
		tag, hasTag := f.Tag.Lookup("opt")
		names := f.Tag.Get("each")
		var err error
		switch {
		case !hasTag && names == "": // 入れ子の構造体
			err = t.bind(f.Type, p, each)
		case !hasTag: // 構造体の配列
			list := strings.Split(names, ",")
			if len(list) != f.Type.Len() {
				return fmt.Errorf("%s: number of each values differs from the array length", f.Name)
			}
			for k, n := range list {
				if err = t.bind(f.Type.Elem(), append(p[:len(p):len(p)], k), n); err != nil {
					break
				}
			}
		case names != "": // 1つのひな型から作る配列
			list := strings.Split(names, ",")
			if len(list) != f.Type.Len() {
				return fmt.Errorf("%s: number of each values differs from the array length", f.Name)
			}
			for k, n := range list {
				if err = t.set(tag, append(p[:len(p):len(p)], k), n); err != nil {
					break
				}
			}
		case strings.Contains(tag, ",") && !strings.HasSuffix(tag, ",rad"): // 項目を並べた配列
			list := strings.Split(tag, ",")
			if len(list) != f.Type.Len() {
				return fmt.Errorf("%s: number of options differs from the array length", f.Name)
			}
			for k, n := range list {
				if err = t.set(n, append(p[:len(p):len(p)], k), each); err != nil {
					break
				}
			}
		default:
			err = t.set(tag, p, each)
		}
		if err != nil {
			return err
		}
	}
	return nil
}

func (t *table) set(tag string, path []int, each string) error {
	name, rad := strings.CutSuffix(tag, ",rad")
	name = strings.ReplaceAll(name, "{}", each)
	it := t.byName[name]
	if it == nil {
		return fmt.Errorf("option %q is not in the table", name)
	}
	if t.paths[it.index] != nil {
		return fmt.Errorf("option %q is bound to two fields", name)
	}
	it.rad, it.each = rad, each
	t.paths[it.index] = path
	return nil
}

// field は、c の中の項目 it の欄を返す。
func (t *table) field(c *Config, it *Item) reflect.Value {
	v := reflect.ValueOf(c).Elem()
	for _, i := range t.paths[it.index] {
		if v.Kind() == reflect.Array {
			v = v.Index(i)
		} else {
			v = v.Field(i)
		}
	}
	return v
}

// Lookup は項目の定義を返す。
func Lookup(name string) (*Item, bool) {
	it, ok := loadTable().byName[name]
	return it, ok
}

// Items は全項目を、MALIB が保存するときの順で返す。返り値を変更してはならない。
func Items() []*Item { return loadTable().items }
