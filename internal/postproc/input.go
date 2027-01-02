package postproc

import (
	"io"
	"path/filepath"
	"regexp"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/bias"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rinex"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
)

// kind は、入力ファイルの種類。
type kind int

const (
	kindRINEX kind = iota // 観測、放送暦、時計。見出しを読むまで区別できない
	kindSP3
	kindL6
	kindRTCM3
	kindBIA
	kindFCB
	kindStat
	kindSBAS
)

func kindOf(path string) kind {
	switch ext := paths.Extension(path); {
	case strings.HasPrefix(ext, ".sp3"), strings.HasPrefix(ext, ".eph"):
		return kindSP3
	case ext == ".l6":
		return kindL6
	case ext == ".rtcm3":
		return kindRTCM3
	case ext == ".bia":
		return kindBIA
	case ext == ".fcb":
		return kindFCB
	case ext == ".stat":
		return kindStat
	case ext == ".sbs", ext == ".ems":
		return kindSBAS
	}
	return kindRINEX
}

// 種類の表示名。
const (
	nameRover = "rover observation file"
	nameBase  = "base station observation file"
	nameNav   = "broadcast ephemeris file"
	nameClock = "precise clock file"
)

var kindName = [...]string{kindRINEX: "RINEX file", kindSP3: "precise ephemeris file", kindL6: "L6 file", kindRTCM3: "RTCM3 file",
	kindBIA: auxdata.NameBIA, kindFCB: auxdata.NameFCB, kindStat: "local correction file", kindSBAS: "SBAS correction file"}

// input は、コマンドラインの1つの入力。
type input struct {
	path  string // 指定のまま
	kind  kind
	role  navstore.Role
	files []string // 日付と * を展開したもの
}

var (
	navName   = regexp.MustCompile(`(?i)([_][A-Z]N\.rnx|\.nav|\.\d\d[nglpqhfc]|brdc.*)$`)
	clockName = regexp.MustCompile(`(?i)\.clk(_\w+)?$`)
)

// guess は、読めないファイルの種類の表示名を、ファイル名から推し量る。obs は、これまでに
// 見つけた観測ファイルの数。
func (in *input) guess(path string, obs int) string {
	base := filepath.Base(path)
	switch {
	case in.kind != kindRINEX:
		return kindName[in.kind]
	case clockName.MatchString(base):
		return nameClock
	case navName.MatchString(base):
		return nameNav
	case obs == 0:
		return nameRover
	}
	return nameBase
}

// data は、読み込んだ入力。
type data struct {
	obs         []gnss.Observation // 時刻、受信機、衛星の順
	nav         *navstore.Store
	corrections []*corrections
	station     [2]gnss.Station // ローバーと基準局の観測点
	*auxdata.Data
}

// observed は、観測のある衛星を返す。
func observed(obs []gnss.Observation) (list []gnss.Sat) {
	var seen [gnss.MaxSat + 1]bool
	for i := range obs {
		if s := obs[i].Sat; !seen[s] {
			seen[s] = true
			list = append(list, s)
		}
	}
	return list
}

func (d *data) close() {
	for _, c := range d.corrections {
		c.close()
	}
	if d.Data != nil {
		d.Data.Close()
	}
}

// checkInputs は、指定されたすべてのファイルがあることを確かめ、入力を展開する。
func (j *Job) checkInputs(r *auxdata.Report) ([]input, error) {
	period := auxdata.Span{Start: j.Start, End: j.End}
	if period.End.IsZero() {
		period.End = period.Start
	}
	inputs := make([]input, 0, len(j.Inputs)+1)
	for _, p := range j.Inputs {
		inputs = append(inputs, input{path: p, kind: kindOf(p)})
	}
	if p := j.SubstituteSSR; p != "" {
		in := input{path: p, kind: kindOf(p), role: navstore.Substitute}
		if in.kind != kindL6 && in.kind != kindRTCM3 {
			r.Errorf("substitute corrections must be a .l6 or .rtcm3 file: %s", p)
		} else {
			inputs = append(inputs, in)
		}
	}
	if period.Start.IsZero() && strings.Contains(strings.Join(j.Inputs, "\n")+j.SubstituteSSR, "%") {
		r.Errorf("input file names with date keywords (such as %%Y) need a start time (-ts)")
		return nil, r.Err()
	}
	obs := 0
	for i := range inputs {
		in := &inputs[i]
		if (in.kind == kindL6 || in.kind == kindRTCM3) && j.Config.Direction != config.Forward && j.Config.Mode != config.Single {
			r.Errorf("corrections in the %s can be used only in time order; set pos1-soltype to forward: %s", kindName[in.kind], in.path)
			continue
		}
		if in.kind == kindStat || in.kind == kindSBAS {
			r.Errorf("%s is not supported yet: %s", kindName[in.kind], in.path)
			continue
		}
		end := period.End
		if in.kind == kindSP3 { // 翌日の初めの値も補間に使う
			end = end.Add(3600)
		}
		for _, p := range paths.ReplacePeriod(in.path, period.Start, end) {
			files := paths.Expand(p)
			if len(files) == 0 {
				r.Errorf("%s not found: %s", in.guess(p, obs), p)
			}
			for _, f := range files {
				if r.CheckFile(in.guess(f, obs), f) {
					in.files = append(in.files, f)
				}
			}
		}
		if n := in.guess(in.path, obs); n == nameRover || n == nameBase {
			obs++
		}
	}
	auxdata.CheckConfigFiles(j.Config, r, period)
	return inputs, r.Err()
}

// load は、入力を読んで、処理期間と比べる。
func (j *Job) load(inputs []input, r *auxdata.Report) (*data, error) {
	d := &data{nav: navstore.New()}
	var (
		broadcast navstore.Broadcast
		precise   navstore.Precise
		biases    navstore.Biases
		rcv       = gnss.Rover
		spans     []func(period auxdata.Span) // 処理期間が決まってから調べること
		sawNav    bool
		given     [kindSBAS + 1]bool // 入力で指定された種類
	)
	overlap := func(what, path string, file, valid auxdata.Span) {
		spans = append(spans, func(p auxdata.Span) { r.Overlap(what, path, file, valid, p) })
	}
	failed := func(what, path string, err error) { r.Errorf("cannot read %s: %s: %v", what, path, err) }

	for i := range inputs {
		in := &inputs[i]
		before := len(d.obs)
		given[in.kind] = true
		for _, path := range in.files {
			switch in.kind {
			case kindRINEX:
				var x rinex.Data
				x.Nav.Params = broadcast.Params // 見出しの値は、ファイルをまたいで引き継ぐ
				opt := rinex.Options{Start: j.Start, End: j.End, Interval: j.Config.Interval, Receiver: rcv, Codes: j.Config.RnxOpt[min(int(rcv), 2)-1]}
				var kind rinex.Kind
				err := auxdata.Parse(path, func(f io.Reader) (err error) { kind, err = x.Read(f, opt); return err })
				if err != nil {
					failed(kindName[in.kind], path, err)
					continue
				}
				broadcast.Params = x.Nav.Params
				switch kind {
				case rinex.Observation:
					j.checkObservations(r, path, &x, rcv, overlap)
					d.obs = append(d.obs, x.Obs...)
					if i := int(rcv - gnss.Rover); i < len(d.station) {
						d.station[i] = x.Station
					}
				case rinex.ClockFile:
					if n := len(x.Clocks); n == 0 {
						r.Errorf("%s has no data: %s", nameClock, path)
					} else {
						s := auxdata.Span{Start: x.Clocks[0].Time, End: x.Clocks[n-1].Time}
						overlap(nameClock, path, s, s.Extend(ephem.MaxAgePrecise))
						precise.Clocks = append(precise.Clocks, x.Clocks...)
					}
				default:
					sawNav = true
					if first, last, ok := x.Nav.Span(j.Config.Systems); ok {
						overlap(nameNav, path, auxdata.Span{Start: first, End: last}, auxdata.Span{Start: first, End: last})
					} else {
						r.Warnf("no broadcast ephemeris for the selected systems: %s", path)
					}
					broadcast.Eph = append(broadcast.Eph, x.Nav.Eph...)
					broadcast.GLO = append(broadcast.GLO, x.Nav.GLO...)
					broadcast.SBAS = append(broadcast.SBAS, x.Nav.SBAS...)
				}
			case kindSP3:
				var p navstore.Precise
				if err := auxdata.Parse(path, func(f io.Reader) error { return ephem.ReadSP3(f, &p) }); err != nil {
					failed(kindName[in.kind], path, err)
				} else if n := len(p.Orbits); n == 0 {
					r.Errorf("%s has no data: %s", kindName[in.kind], path)
				} else {
					s := auxdata.Span{Start: p.Orbits[0].Time, End: p.Orbits[n-1].Time}
					overlap(kindName[in.kind], path, s, s.Extend(ephem.MaxAgePrecise))
					precise.Orbits = append(precise.Orbits, p.Orbits...)
				}
			case kindBIA, kindFCB:
				err := auxdata.Parse(path, func(f io.Reader) error {
					if in.kind == kindFCB {
						return bias.ReadFCB(f, &biases)
					}
					_, err := bias.ReadSINEX(f, &biases)
					return err
				})
				if err != nil {
					failed(kindName[in.kind], path, err)
				}
			case kindL6, kindRTCM3:
				spans = append(spans, func(p auxdata.Span) { j.checkCorrection(r, in, path, p) })
			}
		}
		if in.kind == kindL6 || in.kind == kindRTCM3 {
			d.corrections = append(d.corrections, &corrections{path: in.path, role: in.role, opt: j.Config.RTCMOpt})
		}
		if len(d.obs) > before && rcv < 255 {
			rcv++
		}
	}
	if !sawNav && r.Errors == 0 {
		r.Errorf("no broadcast ephemeris; add a RINEX navigation file to the inputs")
	}

	if j.Config.Mode.Relative() && rcv <= gnss.Rover+1 && r.Errors == 0 {
		r.Errorf("relative positioning needs a %s after the rover file", nameBase)
	}
	period, ok := j.period(d.obs)
	if !ok {
		if r.Errors == 0 {
			r.Errorf("no rover observations")
		}
		return nil, auxdata.ErrInput
	}
	for _, f := range spans {
		f(period)
	}

	d.obs = gnss.SortObservations(d.obs)
	broadcast.Sort()
	d.nav.PutBroadcast(&broadcast)
	if len(precise.Orbits)+len(precise.Clocks) > 0 {
		precise.Sort()
		d.nav.PutPrecise(&precise)
	}
	l := auxdata.Loader{Config: j.Config, Report: r, Period: period, Epoch: d.obs[0].Time, Station: j.Station, Sites: d.station,
		Observed: observed(d.obs), SkipBIA: given[kindBIA], SkipFCB: given[kindFCB]}
	d.Data = l.Load()
	if l.Biases(&biases) || given[kindBIA] || given[kindFCB] {
		d.nav.PutBiases(&biases)
	}
	if r.Errors == 0 {
		j.locateStations(r, d)
	}
	if err := r.Err(); err != nil {
		d.close()
		return nil, err
	}
	return d, nil
}

// period は処理期間を返す。指定の無い側は、ローバーの観測の先頭と末尾にする。
func (j *Job) period(obs []gnss.Observation) (p auxdata.Span, ok bool) {
	for i := range obs {
		if t := obs[i].Time; obs[i].Rcv == gnss.Rover {
			if !ok || t.Sub(p.Start) < 0 {
				p.Start = t
			}
			if !ok || t.Sub(p.End) > 0 {
				p.End = t
			}
			ok = true
		}
	}
	if !j.Start.IsZero() {
		p.Start = j.Start
	}
	if !j.End.IsZero() {
		p.End = j.End
	}
	return p, ok
}

// checkObservations は、観測ファイルに処理期間の観測があることを確かめる。
func (j *Job) checkObservations(r *auxdata.Report, path string, x *rinex.Data, rcv gnss.Receiver, overlap func(what, path string, file, valid auxdata.Span)) {
	what := nameRover
	if rcv != gnss.Rover {
		what = nameBase
	}
	if n := len(x.Obs); n > 0 {
		s := auxdata.Span{Start: x.Obs[0].Time, End: x.Obs[n-1].Time}
		overlap(what, path, s, s.Extend(obsInterval(x.Obs)))
		return
	}
	// 期間の指定で1つも残らなければ、指定なしで読み直して、ファイルの期間を示す。
	var all rinex.Data
	_ = auxdata.Parse(path, func(f io.Reader) error { _, err := all.Read(f, rinex.Options{Receiver: rcv}); return err })
	n := len(all.Obs)
	if n == 0 {
		r.Errorf("%s has no observations: %s", what, path)
		return
	}
	file := auxdata.Span{Start: all.Obs[0].Time, End: all.Obs[n-1].Time}
	asked := auxdata.Span{Start: j.Start, End: j.End}
	if asked.Start.IsZero() {
		asked.Start = file.Start
	}
	if asked.End.IsZero() {
		asked.End = file.End
	}
	if asked.Start.Sub(file.End) <= 0 && asked.End.Sub(file.Start) >= 0 {
		r.Errorf("%s has no observations in the processing period %v: %s", what, asked, path)
		return
	}
	r.Errorf("%s is outside the processing period: %s\n       file   %v\n       period %v", what, path, file, asked)
}

// obsInterval は、観測の間隔(s)を、最初の2つのエポックから求める。
func obsInterval(obs []gnss.Observation) float64 {
	for i := range obs {
		if d := obs[i].Time.Sub(obs[0].Time); d > gtime.Tolerance {
			return d
		}
	}
	return 0
}

// maxCorrectionAge は、SSR の補正を使ってよい時間(s)。
const maxCorrectionAge = 60

func (j *Job) checkCorrection(r *auxdata.Report, in *input, path string, period auxdata.Span) {
	s, ok, err := correctionSpan(path, j.Config.RTCMOpt, period.Start)
	switch {
	case err != nil:
		r.Errorf("cannot read %s: %s: %v", kindName[in.kind], path, err)
		return
	case !ok:
		r.Errorf("%s has no corrections: %s", kindName[in.kind], path)
		return
	}
	if len(in.files) == 1 { // 時刻ごとに切り替えるファイルは、それぞれが一部だけを覆う
		r.Overlap(kindName[in.kind], path, s, s.Extend(maxCorrectionAge), period)
	}
	r.CheckName(kindName[in.kind], path, filepath.Base(path), period)
}
