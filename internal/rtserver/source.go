package rtserver

import (
	"context"
	"errors"
	"io"
	"sync"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// clock は、処理で使う現在の時刻。受信では計算機の時計に、解の時刻との差を加えたもの。再生では、
// 記録したときの時刻。
type clock struct {
	mu      sync.Mutex
	virtual bool
	began   time.Time
	offset  float64    // 計算機の時計に加える時間(s)
	time    gtime.Time // 仮想時計の時刻(GPS時刻)
	tick    int64      // 仮想時計の tick(ms)
}

func systemGPST() gtime.Time { return gtime.UTCToGPS(gtime.SystemClock{}.Now()) }

// GPST は現在の GPS 時刻を返す。
func (c *clock) GPST() gtime.Time {
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.virtual {
		return c.time
	}
	return systemGPST().Add(c.offset)
}

// Now は現在の UTC を返す。解読器が週を決めるために使う。
func (c *clock) Now() gtime.Time { return gtime.GPSToUTC(c.GPST()) }

// Tick は、一定の速さで進む時刻(ms)を返す。
func (c *clock) Tick() int64 {
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.virtual {
		return c.tick
	}
	return time.Since(c.began).Milliseconds()
}

// set は、現在の GPS 時刻を t に合わせる。
func (c *clock) set(t gtime.Time) {
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.virtual {
		c.time = t
	} else {
		c.offset = t.Sub(systemGPST())
	}
}

// advance は、仮想時計を tick まで進める。
func (c *clock) advance(tick int64) {
	c.mu.Lock()
	defer c.mu.Unlock()
	if tick > c.tick {
		c.time, c.tick = c.time.Add(float64(tick-c.tick)*0.001), tick
	}
}

// packet は、1つの入力に届いたデータ。
type packet struct {
	index int // 入力の番号。時間が進んだだけなら負
	stream.Chunk
}

// source は、すべての入力のデータを、届いた順に1つずつ返す。終わりなら io.EOF を返す。
type source interface {
	next(ctx context.Context) (packet, error)
}

// pollInterval は、データが無くても定期の処理を行う間隔。
const pollInterval = 100 * time.Millisecond

// queueLen は、処理を待つデータの数の上限。あふれる分は、読む側が待つ。
const queueLen = 64

// liveSource は、入力ごとの goroutine が届いた順に入れたデータを返す。
type liveSource struct {
	ch     chan packet
	ticker *time.Ticker
	wait   sync.WaitGroup
}

// newLiveSource は、入力の読み込みを始める。ctx を終えて入力をすべて閉じてから、wait で待つこと。
func newLiveSource(ctx context.Context, inputs []*stream.Stream, report func(index int, err error)) *liveSource {
	l := &liveSource{ch: make(chan packet, queueLen), ticker: time.NewTicker(pollInterval)}
	for i, s := range inputs {
		if s == nil {
			continue
		}
		l.wait.Go(func() {
			for {
				c, err := s.Read()
				if err != nil {
					if ctx.Err() == nil {
						report(i, err)
					}
					return
				}
				select {
				case l.ch <- packet{i, c}:
				case <-ctx.Done():
					return
				}
			}
		})
	}
	return l
}

func (l *liveSource) next(ctx context.Context) (packet, error) {
	if err := ctx.Err(); err != nil {
		return packet{}, err
	}
	select {
	case p := <-l.ch:
		return p, nil
	case <-l.ticker.C:
		return packet{index: -1}, nil
	case <-ctx.Done():
		return packet{}, ctx.Err()
	}
}

// virtualSource は、記録したファイルのデータを、記録した時刻の順に、待たずに返す。時刻が同じなら
// 番号の小さい入力を先にするので、いつ実行しても同じ順になる。
type virtualSource struct {
	inputs []*stream.Stream
	head   []packet // 入力ごとの、次のデータ。無ければ index が負
	last   int      // 前に返した入力。データは次の読み込みで上書きされる
	begun  bool
}

func newVirtualSource(inputs []*stream.Stream) *virtualSource {
	return &virtualSource{inputs: inputs, head: make([]packet, len(inputs)), last: -1}
}

func (v *virtualSource) fill(i int) error {
	v.head[i].index = -1
	if v.inputs[i] == nil {
		return nil
	}
	c, err := v.inputs[i].Next()
	if errors.Is(err, io.EOF) {
		return nil
	} else if err != nil {
		return err
	}
	v.head[i] = packet{i, c}
	return nil
}

func (v *virtualSource) next(ctx context.Context) (packet, error) {
	if err := ctx.Err(); err != nil {
		return packet{}, err
	}
	if !v.begun {
		v.begun = true
		for i := range v.inputs {
			if err := v.fill(i); err != nil {
				return packet{}, err
			}
		}
	} else if v.last >= 0 {
		if err := v.fill(v.last); err != nil {
			return packet{}, err
		}
	}
	v.last = -1
	for i := range v.head {
		if v.head[i].index >= 0 && (v.last < 0 || v.head[i].Tick < v.head[v.last].Tick) {
			v.last = i
		}
	}
	if v.last < 0 {
		return packet{}, io.EOF
	}
	return v.head[v.last], nil
}
