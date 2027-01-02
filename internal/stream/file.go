package stream

import (
	"bufio"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"os"
	"path/filepath"
	"sync"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
)

// 時刻タグのファイルは、見出し(文字列60バイト、基準の時刻 tick 4バイト、GPS 時刻の整数秒4バイトと小数
// 8バイト)の後に、書き込みごとの記録(基準からの ms 4バイト、書いた後のファイル位置 4か8バイト)が続く。
// 数はリトルエンディアン。
const (
	tagText = 60
	tagHead = tagText + 4 + 4 + 8
	tagName = "TIMETAG gRTKLIB"
)

// tagFile は、時刻タグのファイルを読む。
type tagFile struct {
	f       *os.File
	r       *bufio.Reader
	time    gtime.Time // 記録を始めた時刻
	tick    uint32     // そのときの、記録した計算機の時計(ms)
	last    int64      // 最後の記録の時刻
	posSize int
}

func openTag(path string, posSize int) (*tagFile, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, fmt.Errorf("cannot open time-tag file: %w", err)
	}
	t := &tagFile{f: f, r: bufio.NewReader(f), posSize: posSize}
	var h [tagHead]byte
	if _, err := io.ReadFull(t.r, h[:]); err != nil || string(h[:7]) != "TIMETAG" {
		f.Close()
		return nil, fmt.Errorf("not a time-tag file: %s", path)
	}
	t.tick = binary.LittleEndian.Uint32(h[tagText:])
	t.time = gtime.Time{Sec: int64(binary.LittleEndian.Uint32(h[tagText+4:])),
		Frac: math.Float64frombits(binary.LittleEndian.Uint64(h[tagText+8:]))}
	if !(t.time.Frac >= 0 && t.time.Frac < 1) {
		f.Close()
		return nil, fmt.Errorf("invalid time in time-tag file: %s", path)
	}
	size := int64(4 + posSize)
	if st, err := f.Stat(); err == nil {
		if n := (st.Size() - tagHead) / size; n > 0 {
			var b [4]byte
			if _, err := f.ReadAt(b[:], tagHead+(n-1)*size); err == nil {
				t.last = int64(binary.LittleEndian.Uint32(b[:]))
			}
		}
	}
	return t, nil
}

// next は次の記録を返す。
func (t *tagFile) next() (tick, pos int64, err error) {
	var b [12]byte
	if _, err := io.ReadFull(t.r, b[:4+t.posSize]); err != nil {
		return 0, 0, io.EOF
	}
	tick = int64(binary.LittleEndian.Uint32(b[:]))
	if t.posSize == 8 {
		return tick, int64(binary.LittleEndian.Uint64(b[4:])), nil
	}
	return tick, int64(binary.LittleEndian.Uint32(b[4:])), nil
}

// replay は、ファイルを読む。時刻タグがあれば、記録したときと同じ間隔で返す。
type replay struct {
	opt  filePath
	name string // 開いたファイル
	f    *os.File
	tag  *tagFile // 無ければ nil

	base   gtime.Time // 再生の基準の時刻
	offset int64      // 基準の時刻から、このファイルの記録の基準までの時間(ms)
	speed  float64
	start  int64 // 再生を始める位置。基準からの ms

	tick  int64 // 読んでいる記録の時刻。基準からの ms
	pos   int64 // 読んだ位置
	until int64 // いまの記録で読める位置
	done  bool  // 記録を読み終えた
	buf   [blockSize]byte

	closed chan struct{}
	once   sync.Once
	mu     sync.Mutex
	began  time.Time
	msg    string
}

func openReplay(path string, o Options) (*replay, error) {
	opt, err := parseFilePath(path)
	if err != nil {
		return nil, err
	}
	r := &replay{opt: opt, speed: opt.speed, start: int64(opt.start * 1000), name: paths.Replace(opt.path, o.Clock.GPST()), closed: make(chan struct{})}
	if opt.path == "" && o.Stdin != nil {
		if r.name, r.f = "stdin", o.Stdin; opt.tag {
			return nil, errors.New("standard input has no time-tag file")
		}
	} else if r.f, err = os.Open(r.name); err != nil {
		return nil, fmt.Errorf("cannot open file: %w", err)
	}
	if st, err := r.f.Stat(); err == nil && st.IsDir() {
		r.f.Close()
		return nil, fmt.Errorf("not a regular file: %s", r.name)
	}
	if opt.tag {
		if r.tag, err = openTag(r.name+".tag", opt.posSize); err != nil {
			r.f.Close()
			return nil, err
		}
		r.base = r.tag.time
	}
	r.tick = r.start
	return r, nil
}

// Sync は、時刻タグのあるファイルの再生を、最初の1つに合わせる。続けて呼ぶ Read か Next より前に使う。
func Sync(list []*Stream) {
	var first *replay
	for _, s := range list {
		if s == nil {
			continue
		}
		r, ok := s.port.(*replay)
		if !ok || r.tag == nil {
			continue
		}
		if first == nil {
			first = r
			continue
		}
		// 同じ計算機で記録したものは、時計の差が正確に分かる。違う計算機なら、見出しの時刻の差を使う。
		byTick := int64(int32(r.tag.tick - first.tag.tick))
		byTime := int64(math.Round(r.tag.time.Sub(first.tag.time) * 1000))
		if r.offset = byTick; max(byTick-byTime, byTime-byTick) > 60000 {
			r.offset = byTime
		}
		r.base, r.speed, r.start, r.tick = first.base, first.speed, first.start, first.start
	}
}

// Recorded は、時刻タグのあるファイルの、記録の始まりと終わりの時刻を返す。
func (s *Stream) Recorded() (first, last gtime.Time, ok bool) {
	r, ok := s.port.(*replay)
	if !ok || r.tag == nil {
		return first, last, false
	}
	t := r.base.Add(float64(r.offset) * 0.001)
	return t, t.Add(float64(r.tag.last) * 0.001), true
}

// StartTime は、時刻タグのあるファイルで、再生を始める時刻を返す。
func (s *Stream) StartTime() (gtime.Time, bool) {
	r, ok := s.port.(*replay)
	if !ok || r.tag == nil {
		return gtime.Time{}, false
	}
	return r.base.Add(float64(r.start) * 0.001), true
}

// Next は、記録した間隔を待たずに、ファイルの次のデータを返す。ファイルでなければ使えない。
func (s *Stream) Next() (Chunk, error) {
	r, ok := s.port.(*replay)
	if !ok {
		return Chunk{}, fmt.Errorf("only file inputs can be replayed with the virtual clock")
	}
	c, err := r.next()
	s.count(&s.in, len(c.Data))
	return c, err
}

// next は、次のデータを返す。Data は、次に呼ぶまで有効。
func (r *replay) next() (Chunk, error) {
	select {
	case <-r.closed:
		return Chunk{}, io.EOF
	default:
	}
	n := int64(blockSize)
	if r.tag != nil {
		for r.pos >= r.until && !r.done {
			tick, pos, err := r.tag.next()
			if err != nil {
				r.done = true // 残りは、最後の記録と同じ時刻とみなす
				break
			}
			r.tick, r.until = max(r.tick, tick+r.offset), pos
		}
		if !r.done {
			n = min(n, r.until-r.pos)
		}
	}
	var k int
	var err error
	if r.tag == nil { // 標準入力などでは、届いた分だけを渡す
		k, err = io.ReadAtLeast(r.f, r.buf[:n], 1)
	} else {
		k, err = io.ReadFull(r.f, r.buf[:n])
	}
	if k == 0 {
		r.mu.Lock()
		r.msg = "end"
		r.mu.Unlock()
		if err == io.ErrUnexpectedEOF {
			err = io.EOF
		}
		return Chunk{}, err
	}
	r.pos += int64(k)
	c := Chunk{Data: r.buf[:k], Tick: r.tick}
	if r.tag != nil {
		c.Time = r.base.Add(float64(r.tick) * 0.001)
	} else {
		r.tick += 10 // 一定の速さで読んだことにする
	}
	return c, nil
}

func (r *replay) read() (Chunk, error) {
	c, err := r.next()
	c.Data = append([]byte(nil), c.Data...)
	if err != nil || r.tag == nil {
		return c, err
	}
	r.mu.Lock()
	if r.began.IsZero() {
		r.began = time.Now()
	}
	due := r.began.Add(time.Duration(float64(c.Tick-r.start) / r.speed * float64(time.Millisecond)))
	r.msg = fmt.Sprintf("T%+.1fs", float64(c.Tick)*0.001)
	r.mu.Unlock()
	if d := time.Until(due); d > 0 {
		t := time.NewTimer(d)
		defer t.Stop()
		select {
		case <-t.C:
		case <-r.closed:
			return Chunk{}, io.EOF
		}
	}
	return c, nil
}

func (r *replay) write([]byte) error { return errReadOnly }

func (r *replay) status() (State, string) {
	r.mu.Lock()
	defer r.mu.Unlock()
	return Connected, r.msg
}

// Close は、待っている read を終わらせる。
func (r *replay) Close() error {
	r.once.Do(func() {
		close(r.closed)
		r.f.Close()
		if r.tag != nil {
			r.tag.f.Close()
		}
	})
	return nil
}

// recorder は、ファイルに書く。一定の時間ごとに、日付の記号を使った次の名前のファイルへ切り替える。
type recorder struct {
	opt    filePath
	clock  Clock
	margin float64

	mu       sync.Mutex
	cur, old *recordFile // old は、切り替えた後もしばらく書き続けるファイル
	last     gtime.Time  // 前に書いた時刻
	err      error
}

type recordFile struct {
	path   string
	f, tag *os.File
	tick   int64
	pos    int64
}

func openRecorder(path string, o Options) (port, error) {
	opt, err := parseFilePath(path)
	if err != nil {
		return nil, err
	}
	r := &recorder{opt: opt, clock: o.Clock, margin: max(o.SwapMargin, 0)}
	if opt.path == "" {
		r.cur = &recordFile{f: os.Stdout}
		return r, nil
	}
	r.cur, err = r.create(o.Clock.GPST())
	return r, err
}

// create は、時刻 t の名前のファイルを作る。
func (r *recorder) create(t gtime.Time) (*recordFile, error) {
	w := &recordFile{path: paths.Replace(r.opt.path, t), tick: r.clock.Tick()}
	if err := os.MkdirAll(filepath.Dir(w.path), 0o777); err != nil {
		return nil, err
	}
	var err error
	if w.f, err = os.Create(w.path); err != nil {
		return nil, fmt.Errorf("cannot create file: %w", err)
	}
	if !r.opt.tag {
		// 前の記録の時刻タグが残っていると、次の再生で誤って使う。
		if old, err := openTag(w.path+".tag", 4); err == nil {
			old.f.Close()
			os.Remove(w.path + ".tag")
		}
		return w, nil
	}
	if w.tag, err = os.Create(w.path + ".tag"); err != nil {
		w.f.Close()
		return nil, fmt.Errorf("cannot create time-tag file: %w", err)
	}
	var h [tagHead]byte
	copy(h[:tagText], tagName)
	now := r.clock.GPST()
	binary.LittleEndian.PutUint32(h[tagText:], uint32(w.tick))
	binary.LittleEndian.PutUint32(h[tagText+4:], uint32(now.Sec))
	binary.LittleEndian.PutUint64(h[tagText+8:], math.Float64bits(now.Frac))
	if _, err = w.tag.Write(h[:]); err != nil {
		w.close()
	}
	return w, err
}

func (w *recordFile) close() error {
	if w == nil || w.f == os.Stdout {
		return nil
	}
	err := w.f.Close()
	if w.tag != nil {
		if e := w.tag.Close(); err == nil {
			err = e
		}
	}
	return err
}

func (w *recordFile) write(b []byte, tick int64, posSize int) error {
	n, err := w.f.Write(b)
	w.pos += int64(n)
	if err != nil || w.tag == nil {
		return err
	}
	var t [12]byte
	binary.LittleEndian.PutUint32(t[:], uint32(tick-w.tick))
	if posSize == 8 {
		binary.LittleEndian.PutUint64(t[4:], uint64(w.pos))
	} else {
		binary.LittleEndian.PutUint32(t[4:], uint32(w.pos))
	}
	_, err = w.tag.Write(t[:4+posSize])
	return err
}

func (r *recorder) read() (Chunk, error) { return Chunk{}, io.EOF }

func (r *recorder) write(b []byte) error {
	r.mu.Lock()
	defer r.mu.Unlock()
	if r.cur == nil {
		return os.ErrClosed
	}
	now := r.clock.GPST()
	err := r.swap(now)
	r.last = now
	tick := r.clock.Tick()
	if e := r.cur.write(b, tick, r.opt.posSize); err == nil {
		err = e
	}
	if r.old != nil {
		if e := r.old.write(b, tick, r.opt.posSize); err == nil {
			err = e
		}
	}
	r.err = err
	return err
}

// swap は、切り替えの時刻をまたいでいれば、ファイルを切り替える。
func (r *recorder) swap(now gtime.Time) error {
	if r.opt.swap <= 0 || r.last.IsZero() {
		return nil
	}
	period := r.opt.swap * 3600
	w0, t0 := r.last.GPS()
	w1, t1 := now.GPS()
	t1 += 604800 * float64(w1-w0)
	crossed := func(shift float64) bool { return math.Floor((t0+shift)/period) < math.Floor((t1+shift)/period) }
	var err error
	if crossed(r.margin) && r.old == nil {
		if at := now.Add(r.margin); paths.Replace(r.opt.path, at) != r.cur.path {
			var next *recordFile
			if next, err = r.create(at); err == nil {
				r.old, r.cur = r.cur, next
			}
		}
	}
	if crossed(-r.margin) && r.old != nil {
		if e := r.old.close(); err == nil {
			err = e
		}
		r.old = nil
	}
	return err
}

func (r *recorder) status() (State, string) {
	r.mu.Lock()
	defer r.mu.Unlock()
	switch {
	case r.cur == nil:
		return Closed, ""
	case r.err != nil:
		return Failed, r.err.Error()
	}
	return Connected, r.cur.path
}

func (r *recorder) Close() error {
	r.mu.Lock()
	defer r.mu.Unlock()
	err := r.cur.close()
	if e := r.old.close(); err == nil {
		err = e
	}
	r.cur, r.old = nil, nil
	return err
}
