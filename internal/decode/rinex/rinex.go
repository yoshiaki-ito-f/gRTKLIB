// Package rinex は、RINEX 2、3、4 の観測、航法、時計のファイルを読む。
package rinex

import (
	"bufio"
	"errors"
	"fmt"
	"io"
	"math"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// ErrFormat は、RINEX ではないファイル。
var ErrFormat = errors.New("RINEX の見出しがありません")

// Options は読み方の指定。
type Options struct {
	Start, End gtime.Time // 観測の範囲。ゼロ値なら制限しない
	Interval   float64    // 観測を間引く間隔(s)。0 なら間引かない
	Receiver   gnss.Receiver
	// Codes は、MALIB の RINEX オプション(misc-rnxopt1)。"-SYS=GE" は読む系、
	// "-GL2X" は使う信号、"-GL2X=0.25" は位相に足す値(cycle)。
	Codes string
}

// Clock は、時計ファイルの1つの時刻の値。
type Clock struct {
	Time  gtime.Time
	Bias  [gnss.MaxSat + 1]float64 // 衛星時計(s)。0 は値なし
	Sigma [gnss.MaxSat + 1]float32
}

// Data は、読んだ内容。Read を繰り返すと、後ろに加わる。
type Data struct {
	Station gnss.Station // 最後に読んだ観測ファイルの観測点
	Obs     []gnss.Observation
	Nav     navstore.Broadcast
	Clocks  []Clock
}

// Kind はファイルの種類。値は見出しの文字。
type Kind byte

const (
	Observation Kind = 'O'
	Navigation  Kind = 'N'
	ClockFile   Kind = 'C'
)

// 見出しで決まる、本文の読み方。
type decoder struct {
	sc    lines
	opt   Options
	out   *Data
	ver   int // 版×100
	sys   gnss.System
	kind  byte
	scale timeSystem
	types [len(sysLetters)][]string // 系ごとの観測コード("C1C" など)
	mask  gnss.System
}

type timeSystem byte

const (
	gpsTime timeSystem = iota // Galileo、QZSS、BeiDou の時刻も読み替えない(MALIB と同じ)
	utcTime
)

const sysLetters = "GREJSCI"

var letterSystems = [len(sysLetters)]gnss.System{
	gnss.GPS, gnss.GLONASS, gnss.Galileo, gnss.QZSS, gnss.SBAS, gnss.BeiDou, gnss.NavIC,
}

func systemIndex(sys gnss.System) int {
	for i, s := range letterSystems {
		if s == sys {
			return i
		}
	}
	return 0
}

// Read は r を読んで d に加え、ファイルの種類を返す。RINEX でなければ ErrFormat を返す。
// 本文が途中で切れているか壊れていれば、読めたところまでを加える。
func (d *Data) Read(r io.Reader, opt Options) (Kind, error) {
	dec := decoder{sc: lines{r: bufio.NewReaderSize(r, 1<<16)}, opt: opt, out: d, mask: systemMask(opt.Codes)}
	ok := dec.header()
	if dec.sc.err != nil {
		return 0, dec.sc.err
	}
	if !ok {
		return 0, ErrFormat
	}
	kind := Kind(dec.kind)
	switch dec.kind {
	case 'O':
		dec.observations()
	case 'N':
		dec.navigation()
	case 'G':
		dec.sys, kind = gnss.GLONASS, Navigation
		dec.navigation()
	case 'H':
		dec.sys, kind = gnss.SBAS, Navigation
		dec.navigation()
	case 'J':
		dec.sys, kind = gnss.QZSS, Navigation
		dec.navigation()
	case 'L':
		dec.sys, kind = gnss.Galileo, Navigation
		dec.navigation()
	case 'C':
		dec.clocks()
	default:
		return 0, fmt.Errorf("%w: 種類 %q には対応していません", ErrFormat, dec.kind)
	}
	return kind, dec.sc.err
}

// systemMask は "-SYS=GRE" の指定を読む。無ければすべての系。
func systemMask(opt string) gnss.System {
	_, s, ok := strings.Cut(opt, "-SYS=")
	if !ok {
		return ^gnss.NoSystem
	}
	s, _, _ = strings.Cut(s, " ")
	var m gnss.System
	for _, c := range s {
		if i := strings.IndexRune(sysLetters, c); i >= 0 {
			m |= letterSystems[i]
		}
	}
	return m
}

// lines は1行ずつ読む。返した行は次に読むまで有効。
type lines struct {
	r   *bufio.Reader
	buf []byte
	err error // EOF 以外の誤り
}

// maxLine は1行の長さの上限。長すぎる行は残りを捨てる。
const maxLine = 1 << 16

func (l *lines) next() ([]byte, bool) {
	b, err := l.r.ReadSlice('\n')
	if err == bufio.ErrBufferFull {
		l.buf = append(l.buf[:0], b...)
		for err == bufio.ErrBufferFull {
			b, err = l.r.ReadSlice('\n')
			if len(l.buf) < maxLine {
				l.buf = append(l.buf, b...)
			}
		}
		b = l.buf
	}
	if err != nil && err != io.EOF {
		l.err = err
		return nil, false
	}
	if len(b) == 0 {
		return nil, false
	}
	for len(b) > 0 && (b[len(b)-1] == '\n' || b[len(b)-1] == '\r') {
		b = b[:len(b)-1]
	}
	return b, true
}

// field は、行の i 文字目から n 文字を返す。行が短ければ、あるところまで。
func field(b []byte, i, n int) []byte {
	if i >= len(b) {
		return nil
	}
	return b[i:min(i+n, len(b))]
}

func text(b []byte, i, n int) string { return strings.TrimRight(string(field(b, i, n)), " ") }

// num は欄を実数として読む。読めなければ 0。
func num(b []byte, i, n int) float64 {
	v, _ := parseFloat(field(b, i, n))
	return v
}

func integer(b []byte, i, n int) int { return toInt(num(b, i, n)) }

// toInt は 0 に近い側に丸める。int32 に収まらない値は 0 とする。
func toInt(v float64) int {
	if !(math.Abs(v) < 1<<31) {
		return 0
	}
	return int(v)
}

// epoch は「年 月 日 時 分 秒」を読む。
func epoch(b []byte, i, n int) (gtime.Time, bool) {
	t, err := gtime.ParseCalendar(string(field(b, i, n)))
	return t, err == nil
}
