package postproc

import (
	"bufio"
	"io"
	"os"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/qzsl6"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
)

type decoder interface {
	Byte(b byte) decode.Event
	Time() gtime.Time
	SSR() *navstore.SSRTable
	TakeRegion() *navstore.Region
}

func newDecoder(path string, opt decode.Options) decoder {
	if paths.Extension(path) == ".l6" {
		return qzsl6.New(opt)
	}
	return rtcm3.New(opt)
}

// corrections は、補正の1つのファイル(L6 か RTCM3)を、エポックの時刻まで読み進める。
type corrections struct {
	path string // 時刻で置き換える前のパス
	role navstore.Role
	opt  string

	name string // 開いているファイル
	file *os.File
	r    *bufio.Reader
	dec  decoder
}

// advance は、時刻 t までの補正を読んで nav に入れる。
func (c *corrections) advance(t gtime.Time, nav *navstore.Store) error {
	if name := paths.Replace(c.path, t); name != c.name {
		c.close()
		f, err := os.Open(name)
		if err != nil {
			return err
		}
		c.name, c.file, c.r = name, f, bufio.NewReaderSize(f, 1<<16)
		if c.dec == nil {
			c.dec = newDecoder(name, decode.Options{Time: t, Codes: c.opt})
		}
	}
	if c.r == nil {
		return nil
	}
	// 取り込みと読み込みの順は、MALIB と同じく形式によって違う。
	l6 := paths.Extension(c.path) == ".l6"
	for c.dec.Time().Sub(t) < 1e-3 {
		if l6 {
			c.store(t, nav)
		}
		if err := next(c.dec, c.r); err == io.EOF {
			break
		} else if err != nil {
			return err
		}
		if !l6 {
			c.store(t, nav)
		}
	}
	return nil
}

// next は、次の1つのメッセージを解読する。
func next(d decoder, r *bufio.Reader) error {
	for {
		b, err := r.ReadByte()
		if err != nil {
			return err
		}
		if d.Byte(b) != decode.None {
			return nil
		}
	}
}

// store は、時刻 t までに有効になった補正を取り込む。
func (c *corrections) store(t gtime.Time, nav *navstore.Store) {
	table := c.dec.SSR()
	for s, v := range table.Updated() {
		if nav.PutSSR(c.role, s, v, t) {
			table.Clear(s)
		}
	}
	if r := c.dec.TakeRegion(); r != nil {
		nav.PutRegion(r)
	}
}

func (c *corrections) close() {
	if c.file != nil {
		c.file.Close()
	}
	c.file, c.r = nil, nil
}

// correctionSpan は、補正のファイルの先頭と末尾の時刻を調べる。週は near に最も近いとみなす。
func correctionSpan(path, opt string, near gtime.Time) (s auxdata.Span, ok bool, err error) {
	const tail = 1 << 20 // 末尾の時刻は、最後の部分だけを読んで調べる
	f, err := os.Open(path)
	if err != nil {
		return s, false, err
	}
	defer f.Close()

	// scan は、時刻を持つメッセージの、最初か最後の時刻を返す。
	scan := func(last bool) (t gtime.Time, ok bool, err error) {
		d := newDecoder(path, decode.Options{Time: near, Codes: opt})
		r := bufio.NewReader(f)
		for {
			b, err := r.ReadByte()
			if err == io.EOF {
				return t, ok, nil
			} else if err != nil {
				return t, false, err
			}
			if e := d.Byte(b); (e == decode.Observation || e == decode.Correction) && !d.Time().IsZero() {
				if t, ok = d.Time(), true; !last {
					return t, true, nil
				}
			}
		}
	}
	if s.Start, ok, err = scan(false); err != nil || !ok {
		return s, false, err
	}
	if st, err := f.Stat(); err == nil {
		if _, err := f.Seek(max(st.Size()-tail, 0), io.SeekStart); err != nil {
			return s, false, err
		}
	}
	s.End, ok, err = scan(true)
	return s, ok, err
}
