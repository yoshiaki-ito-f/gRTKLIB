package rtserver

import (
	"bytes"
	"io"
	"runtime/debug"
	"slices"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/binex"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/qzsl6"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rtcm3"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

// decoder は、どの形式にも共通の解読器。
type decoder interface{ Byte(b byte) decode.Event }

// 形式によって持っている機能。
type (
	observer  interface{ Observations() []gnss.Observation }
	ephemeris interface {
		Ephemeris() (*navstore.Ephemeris, *navstore.GLOEphemeris)
	}
	stationer interface{ Station() *gnss.Station }
	corrector interface {
		SSR() *navstore.SSRTable
		TakeRegion() *navstore.Region
	}
	channeler interface{ SetGLOChannel(s gnss.Sat, fcn int) }
)

// Counts は、1つの入力から解読したものの数。
type Counts struct {
	Obs, Eph, GLOEph, Station, SSR, Errors int
	RTCM                                   map[int]int // RTCM3 のメッセージの番号ごとの数
}

// input は、1つの入力の解読の状態。
type input struct {
	index  int
	format config.InputFormat
	opt    decode.Options
	dec    decoder // SP3 では nil
	path   []byte  // SP3 の、届いている途中のファイル名
	counts Counts
}

// newDecoder は、形式 f の解読器を作る。
func newDecoder(f config.InputFormat, opt decode.Options) decoder {
	switch f {
	case config.InputRTCM3:
		return rtcm3.New(opt)
	case config.InputBINEX:
		return binex.New(opt)
	case config.InputL6:
		return qzsl6.New(opt)
	}
	return nil
}

// receive は、入力 in に届いたデータを解読して、1つずつ処理する。
func (s *Server) receive(in *input, b []byte) {
	if in.format == config.InputSP3 {
		s.receivePath(in, b)
		return
	}
	for len(b) > 0 {
		b = b[s.decode(in, b):]
	}
}

// decode は、b を解読して、読んだ長さを返す。解読器や測位計算の中で回復できない誤りが起きたら、それ
// だけを作り直して、残りのデータから続ける。
func (s *Server) decode(in *input, b []byte) (n int) {
	defer func() {
		if e := recover(); e != nil {
			s.logf(Error, "internal error while processing input%d data; decoder and positioning were reset: %v\n%s", in.index+1, e, debug.Stack())
			in.counts.Errors++
			in.opt.Time = s.clock.GPST()
			in.dec = newDecoder(in.format, in.opt)
			s.restartSession()
		}
	}()
	for _, c := range b {
		n++
		if ev := in.dec.Byte(c); ev != decode.None {
			s.event(in, ev)
		}
	}
	return n
}

// event は、解読できた1つのものを処理する。
func (s *Server) event(in *input, ev decode.Event) {
	switch ev {
	case decode.Observation:
		in.counts.Obs++
		s.observation(in, in.dec.(observer).Observations())
	case decode.Ephemeris:
		s.ephemeris(in)
	case decode.Station:
		in.counts.Station++
		if p := s.cfg.Antenna[1].PosType; in.index == base && (p == config.PosRTCM || p == config.PosRaw) {
			s.setBase(stationPos(in.dec.(stationer).Station()))
		}
	case decode.Correction:
		s.correction(in)
	case decode.Invalid:
		if in.format != config.InputL6 { // L6 では、中身の無いメッセージや途中のメッセージも含むので、数えない
			in.counts.Errors++
		}
	}
}

// stationPos は、受信した観測点の情報から、アンテナの基準点の位置を求める。
func stationPos(sta *gnss.Station) coord.ECEF {
	r := sta.Pos
	g := r.Geodetic()
	var d coord.ECEF
	if sta.DeltaECEF {
		d = g.ToECEF(coord.ENU{0, 0, -sta.Height})
		for i := range d {
			d[i] += sta.Delta[i]
		}
	} else {
		d = g.ToECEF(coord.ENU(sta.Delta))
	}
	for i := range r {
		r[i] += d[i]
	}
	return r
}

// observation は、使わない衛星を除いた観測を保管し、ローバーの観測なら測位する。
func (s *Server) observation(in *input, obs []gnss.Observation) {
	if in.index > base {
		return
	}
	list := make([]gnss.Observation, 0, len(obs))
	for _, o := range obs {
		if s.cfg.Systems.Has(o.Sat.System()) && s.cfg.ExclSats[o.Sat] != gnss.Exclude {
			o.Rcv = gnss.Rover + gnss.Receiver(in.index)
			list = append(list, o)
		}
	}
	list = gnss.SortObservations(list)
	s.obs[in.index] = list
	if in.index == base {
		s.averageBase(list)
	} else if len(list) > 0 {
		s.epoch()
	}
}

// averageBase は、ant2-postype=single のとき、基準局の単独測位の平均を更新する。
func (s *Server) averageBase(obs []gnss.Observation) {
	if s.cfg.Antenna[1].PosType != config.PosSingle || !s.cfg.Mode.Relative() || s.cfg.Mode == config.MovingBase {
		return
	}
	k := s.keep
	if s.cfg.MaxAveEp <= 0 || k.BaseCount < s.cfg.MaxAveEp {
		var sol solution.Solution
		if _, err := s.single.Solve(obs, k.Nav, &sol); err == nil {
			k.BaseCount++
			for i := range k.Base {
				k.Base[i] += (sol.Pos[i] - k.Base[i]) / float64(k.BaseCount)
			}
		}
	}
	s.setBase(k.Base)
}

func (s *Server) ephemeris(in *input) {
	use := s.cfg.Server.NavMsg == 0 || s.cfg.Server.NavMsg == in.index+1
	eph, glo := in.dec.(ephemeris).Ephemeris()
	switch {
	case eph != nil:
		if in.counts.Eph++; use {
			s.keep.Nav.PutEphemeris(eph)
		}
	case glo != nil:
		if in.counts.GLOEph++; use {
			s.keep.Nav.PutGLOEphemeris(glo)
			for _, x := range s.inputs {
				if c, ok := x.dec.(channeler); ok {
					c.SetGLOChannel(glo.Sat, glo.FCN)
				}
			}
		}
	default:
		in.counts.Eph++
		if d, ok := in.dec.(interface {
			SBASEphemeris() *navstore.SBASEphemeris
		}); ok && use {
			if e := d.SBASEphemeris(); e != nil {
				s.keep.Nav.PutSBASEphemeris(e)
			}
		}
	}
}

func (s *Server) correction(in *input) {
	d := in.dec.(corrector)
	in.counts.SSR++
	table := d.SSR()
	for sat, v := range table.Updated() {
		if role := s.cfg.Server.Input[in.index].SSR; role < 0 || s.keep.Nav.PutSSR(navstore.Role(role), sat, v) {
			table.Clear(sat)
		}
	}
	if r := d.TakeRegion(); r != nil {
		s.keep.Nav.PutRegion(r)
	}
}

// receivePath は、CR と LF で終わるファイル名を受けて、その精密暦を読む。
func (s *Server) receivePath(in *input, b []byte) {
	const maxPath = 1024
	in.path = append(in.path, b...)
	for {
		line, rest, ok := bytes.Cut(in.path, []byte("\r\n"))
		if !ok {
			if len(in.path) > maxPath {
				in.path = nil
				in.counts.Errors++
			}
			return
		}
		name := string(line)
		in.path = slices.Clone(rest)
		if name == "" {
			continue
		}
		var p navstore.Precise
		if err := auxdata.Parse(name, func(f io.Reader) error { return ephem.ReadSP3(f, &p) }); err != nil || len(p.Orbits) == 0 {
			s.logf(Error, "cannot read precise ephemeris file: %s: %v", name, err)
			in.counts.Errors++
			continue
		}
		p.Sort()
		s.keep.Nav.PutPrecise(&p)
		in.counts.Eph++
	}
}

// pump は、命令を1つの入力に順に送る。送る間の待ち時間で、受信と測位を止めないためのもの。
func (s *Server) pump(i int, st *stream.Stream, start string) {
	if start != "" {
		for st.Status().State < stream.Connected {
			if !s.sleep(pollInterval) {
				return
			}
		}
		s.command(i, st, start)
	}
	for {
		select {
		case text := <-s.commands[i]:
			s.command(i, st, text)
		case <-s.ctx.Done():
			return
		}
	}
}

func (s *Server) command(i int, st *stream.Stream, text string) {
	if err := st.SendCommand(s.ctx, text); err != nil && s.ctx.Err() == nil {
		s.logf(Warning, "cannot send command to input%d: %v", i+1, err)
	}
}
