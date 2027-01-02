package rtserver

import (
	"maps"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// Located は、解と、そのときの基準局の位置。
type Located struct {
	solution.Solution
	Base coord.ECEF
}

// Status は、ある時点の処理の内容の写し。書き換えてはならない。
type Status struct {
	Time      gtime.Time // 処理で使う現在の時刻
	Obs       [2][]gnss.Observation
	Result    *engine.Result // まだ無ければ nil
	Interval  float64        // 前の解からの時間(s)
	Nav       *navstore.Live
	Base      coord.ECEF
	BaseCount int // 平均した基準局の単独測位の数
	Counts    [numInputs]Counts
	Cost      time.Duration // 最後の1エポックの計算時間
	Epochs    int           // 測位したエポックの数
	Skipped   int           // 時刻が進まないため使わなかったエポックの数
}

// publish は、前の写しから変わっていれば、新しい写しを公開する。
func (s *Server) publish() {
	now := time.Now()
	if !s.publishAll && now.Sub(s.published) < statusInterval {
		return
	}
	s.published = now
	st := &Status{Time: s.clock.GPST(), Obs: s.obs, Interval: s.interval, Nav: s.keep.Nav.Clone(), Base: s.base,
		BaseCount: s.keep.BaseCount, Cost: s.cost, Epochs: s.epochs, Skipped: s.skipped}
	if s.last != nil {
		if old := s.status.Load(); !s.dirty && old != nil && old.Result != nil {
			st.Result = old.Result
		} else {
			st.Result = s.last.Clone()
		}
	}
	s.dirty = false
	for _, in := range s.inputs {
		c := in.counts
		if d, ok := in.dec.(interface{ Messages() map[int]int }); ok {
			c.RTCM = maps.Clone(d.Messages())
		}
		st.Counts[in.index] = c
	}
	s.status.Store(st)
}

// Status は、最後に公開した写しを返す。
func (s *Server) Status() *Status { return s.status.Load() }

// Began は、測位を始めた時刻を返す。
func (s *Server) Began() time.Time { return s.began }

// Config は、この測位の設定を返す。書き換えてはならない。
func (s *Server) Config() *config.Config { return s.cfg }

// TakeSolutions は、前に呼んだ後に求めた解を返す。多すぎれば、古いものだけが残っている。
func (s *Server) TakeSolutions() []Located {
	s.solutions.Lock()
	defer s.solutions.Unlock()
	l := s.solutions.list
	s.solutions.list = nil
	return l
}

// StreamInfo は、1つの入出力の状態。
type StreamInfo struct {
	Name, Path string
	Type       config.StreamType
	Input      config.InputFormat // 入力の形式
	Output     config.SolFormat   // 出力の形式
	stream.Status
}

// Streams は、入力、出力、記録の順に状態を返す。
func Streams(c *config.Config, s *Server) []StreamInfo {
	v := &c.Server
	var list []StreamInfo
	add := func(i StreamInfo, st *stream.Stream) {
		if st != nil {
			i.Status = st.Status()
		}
		list = append(list, i)
	}
	var run Server
	if s != nil {
		run.streams, run.logs, run.outputs = s.streams, s.logs, s.outputs
	}
	for i, x := range v.Input {
		add(StreamInfo{Name: "input" + string(rune('1'+i)), Path: x.Path, Type: x.Type, Input: x.Format}, run.streams[i])
	}
	for i, x := range v.Output {
		add(StreamInfo{Name: "output" + string(rune('1'+i)), Path: x.Path, Type: x.Type, Output: x.Format}, run.outputs[i].st)
	}
	for i, x := range v.Log {
		add(StreamInfo{Name: "log" + string(rune('1'+i)), Path: x.Path, Type: x.Type}, run.logs[i])
	}
	return list
}
