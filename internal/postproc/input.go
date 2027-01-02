package postproc

import (
	"errors"
	"io"
	"os"
	"path/filepath"
	"regexp"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/bias"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/rinex"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/quality"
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
	switch ext := extension(path); {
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
	nameRover = "ローバーの観測ファイル"
	nameBase  = "基準局の観測ファイル"
	nameNav   = "放送暦ファイル"
	nameClock = "精密時計ファイル"
)

var kindName = [...]string{kindRINEX: "RINEXファイル", kindSP3: "精密暦ファイル", kindL6: "L6ファイル", kindRTCM3: "RTCM3ファイル",
	kindBIA: "BIAS-SINEXファイル", kindFCB: "FCBファイル", kindStat: "局所補正ファイル", kindSBAS: "SBASの補正ファイル"}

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

// checkFile は、ファイルが読めて空でないことを確かめる。
func (r *report) checkFile(what, path string) bool {
	f, err := os.Open(path)
	if errors.Is(err, os.ErrNotExist) {
		r.errorf("%sがありません: %s", what, path)
		return false
	}
	if err == nil {
		defer f.Close()
		_, err = f.Read(make([]byte, 1))
		if err == io.EOF {
			r.errorf("%sが空です: %s", what, path)
			return false
		}
	}
	if err != nil {
		r.errorf("%sが読めません: %s: %v", what, path, errors.Unwrap(err))
		return false
	}
	return true
}

// data は、読み込んだ入力。
type data struct {
	obs         []gnss.Observation // 時刻、受信機、衛星の順
	nav         *navstore.Store
	ref         *engine.Reference
	corrections []*corrections
	station     [2]gnss.Station // ローバーと基準局の観測点
	geoid       coord.Geoid
	geoidFile   io.Closer
}

func (d *data) close() {
	for _, c := range d.corrections {
		c.close()
	}
	if d.geoidFile != nil {
		d.geoidFile.Close()
	}
}

// checkInputs は、指定されたすべてのファイルがあることを確かめ、入力を展開する。
func (j *Job) checkInputs(r *report) ([]input, error) {
	period := span{j.Start, j.End}
	if period.end.IsZero() {
		period.end = period.start
	}
	inputs := make([]input, 0, len(j.Inputs)+1)
	for _, p := range j.Inputs {
		inputs = append(inputs, input{path: p, kind: kindOf(p)})
	}
	if p := j.SubstituteSSR; p != "" {
		in := input{path: p, kind: kindOf(p), role: navstore.Substitute}
		if in.kind != kindL6 && in.kind != kindRTCM3 {
			r.errorf("代替の補正は、拡張子が .l6 か .rtcm3 のファイルで指定してください: %s", p)
		} else {
			inputs = append(inputs, in)
		}
	}
	if period.start.IsZero() && strings.Contains(strings.Join(j.Inputs, "\n")+j.SubstituteSSR, "%") {
		r.errorf("入力のファイル名に日付の記号(%%Y など)を使うときは、処理期間の始まり(-ts)を指定してください")
		return nil, r.err()
	}
	obs := 0
	for i := range inputs {
		in := &inputs[i]
		if (in.kind == kindL6 || in.kind == kindRTCM3) && j.Config.Direction != config.Forward && j.Config.Mode != config.Single {
			r.errorf("%sの補正は時刻順にしか使えないため、pos1-soltype は forward にしてください: %s", kindName[in.kind], in.path)
			continue
		}
		if in.kind == kindStat || in.kind == kindSBAS {
			r.errorf("%sにはまだ対応していません: %s", kindName[in.kind], in.path)
			continue
		}
		end := period.end
		if in.kind == kindSP3 { // 翌日の初めの値も補間に使う
			end = end.Add(3600)
		}
		for _, p := range replacePeriod(in.path, period.start, end) {
			files := expand(p)
			if len(files) == 0 {
				r.errorf("%sがありません: %s", in.guess(p, obs), p)
			}
			for _, f := range files {
				if r.checkFile(in.guess(f, obs), f) {
					in.files = append(in.files, f)
				}
			}
		}
		if n := in.guess(in.path, obs); n == nameRover || n == nameBase {
			obs++
		}
	}
	for _, f := range j.configFiles() {
		if f.path == "" {
			continue
		}
		for _, p := range replacePeriod(f.path, period.start, period.end) {
			if strings.Contains(p, "%") {
				continue // 日付は、観測を読んだ後で決まる
			}
			files := expand(p)
			if len(files) == 0 {
				r.errorf("%sがありません: %s", f.what, p)
			}
			for _, p := range files {
				r.checkFile(f.what, p)
			}
		}
	}
	return inputs, r.err()
}

type configFile struct{ what, path string }

// configFiles は、設定で指定された入力ファイルを返す。
func (j *Job) configFiles() []configFile {
	f := &j.Config.Files
	list := []configFile{
		{"衛星アンテナファイル", f.SatAnt}, {"受信アンテナファイル", f.RcvAnt}, {"観測点の位置のファイル", f.StaPos},
		{"IONEXファイル", f.Iono}, {"DCBファイル", f.DCB}, {"ERPファイル", f.EOP}, {"海洋荷重ファイル", f.BLQ},
		{kindName[kindFCB], f.FCB}, {kindName[kindBIA], f.BIA}, {"仰角マスクファイル", f.Mask}, {"衛星除外ファイル", f.ExclSats},
	}
	if m, path := j.Config.GeoidModel(); m != coord.GeoidEmbedded {
		list = append(list, configFile{"ジオイドファイル", path})
	}
	return list
}

// parse は、ファイルを開いて f で読む。
func parse(path string, f func(io.Reader) error) error {
	fp, err := os.Open(path)
	if err != nil {
		return err
	}
	defer fp.Close()
	return f(fp)
}

// load は、入力を読んで、処理期間と比べる。
func (j *Job) load(inputs []input, r *report) (*data, error) {
	d := &data{nav: navstore.New(), ref: new(engine.Reference)}
	var (
		broadcast navstore.Broadcast
		precise   navstore.Precise
		biases    navstore.Biases
		rcv       = gnss.Rover
		spans     []func(period span) // 処理期間が決まってから調べること
		sawNav    bool
		given     [kindSBAS + 1]bool // 入力で指定された種類
	)
	overlap := func(what, path string, file, valid span) {
		spans = append(spans, func(p span) { r.overlap(what, path, file, valid, p) })
	}
	failed := func(what, path string, err error) { r.errorf("%sが読めません: %s: %v", what, path, err) }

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
				err := parse(path, func(f io.Reader) (err error) { kind, err = x.Read(f, opt); return err })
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
						r.errorf("%sに値がありません: %s", nameClock, path)
					} else {
						s := span{x.Clocks[0].Time, x.Clocks[n-1].Time}
						overlap(nameClock, path, s, s.extend(ephem.MaxAgePrecise))
						precise.Clocks = append(precise.Clocks, x.Clocks...)
					}
				default:
					sawNav = true
					if first, last, ok := x.Nav.Span(j.Config.Systems); ok {
						overlap(nameNav, path, span{first, last}, span{first, last})
					} else {
						r.warnf("使う衛星系の放送暦がありません: %s", path)
					}
					broadcast.Eph = append(broadcast.Eph, x.Nav.Eph...)
					broadcast.GLO = append(broadcast.GLO, x.Nav.GLO...)
					broadcast.SBAS = append(broadcast.SBAS, x.Nav.SBAS...)
				}
			case kindSP3:
				var p navstore.Precise
				if err := parse(path, func(f io.Reader) error { return ephem.ReadSP3(f, &p) }); err != nil {
					failed(kindName[in.kind], path, err)
				} else if n := len(p.Orbits); n == 0 {
					r.errorf("%sに値がありません: %s", kindName[in.kind], path)
				} else {
					s := span{p.Orbits[0].Time, p.Orbits[n-1].Time}
					overlap(kindName[in.kind], path, s, s.extend(ephem.MaxAgePrecise))
					precise.Orbits = append(precise.Orbits, p.Orbits...)
				}
			case kindBIA, kindFCB:
				err := parse(path, func(f io.Reader) error {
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
				spans = append(spans, func(p span) { j.checkCorrection(r, in, path, p) })
			}
		}
		if in.kind == kindL6 || in.kind == kindRTCM3 {
			d.corrections = append(d.corrections, &corrections{path: in.path, role: in.role, opt: j.Config.RTCMOpt})
		}
		if len(d.obs) > before && rcv < 255 {
			rcv++
		}
	}
	if !sawNav && r.errors == 0 {
		r.errorf("放送暦がありません。RINEXの航法ファイルを入力に加えてください")
	}

	if j.Config.Mode.Relative() && rcv <= gnss.Rover+1 && r.errors == 0 {
		r.errorf("相対測位には、ローバーの後に、%sを指定してください", nameBase)
	}
	period, ok := j.period(d.obs)
	if !ok {
		if r.errors == 0 {
			r.errorf("ローバーの観測がありません")
		}
		return nil, ErrInput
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
	if j.loadConfigFiles(r, d, &biases, given[kindBIA], given[kindFCB], period) || given[kindBIA] || given[kindFCB] {
		d.nav.PutBiases(&biases)
	}
	if r.errors == 0 {
		j.locateStations(r, d)
	}
	if err := r.err(); err != nil {
		d.close()
		return nil, err
	}
	return d, nil
}

// period は処理期間を返す。指定の無い側は、ローバーの観測の先頭と末尾にする。
func (j *Job) period(obs []gnss.Observation) (p span, ok bool) {
	for i := range obs {
		if t := obs[i].Time; obs[i].Rcv == gnss.Rover {
			if !ok || t.Sub(p.start) < 0 {
				p.start = t
			}
			if !ok || t.Sub(p.end) > 0 {
				p.end = t
			}
			ok = true
		}
	}
	if !j.Start.IsZero() {
		p.start = j.Start
	}
	if !j.End.IsZero() {
		p.end = j.End
	}
	return p, ok
}

// checkObservations は、観測ファイルに処理期間の観測があることを確かめる。
func (j *Job) checkObservations(r *report, path string, x *rinex.Data, rcv gnss.Receiver, overlap func(what, path string, file, valid span)) {
	what := nameRover
	if rcv != gnss.Rover {
		what = nameBase
	}
	if n := len(x.Obs); n > 0 {
		s := span{x.Obs[0].Time, x.Obs[n-1].Time}
		overlap(what, path, s, s.extend(obsInterval(x.Obs)))
		return
	}
	// 期間の指定で1つも残らなければ、指定なしで読み直して、ファイルの期間を示す。
	var all rinex.Data
	_ = parse(path, func(f io.Reader) error { _, err := all.Read(f, rinex.Options{Receiver: rcv}); return err })
	n := len(all.Obs)
	if n == 0 {
		r.errorf("%sに観測がありません: %s", what, path)
		return
	}
	file := span{all.Obs[0].Time, all.Obs[n-1].Time}
	asked := span{j.Start, j.End}
	if asked.start.IsZero() {
		asked.start = file.start
	}
	if asked.end.IsZero() {
		asked.end = file.end
	}
	if asked.start.Sub(file.end) <= 0 && asked.end.Sub(file.start) >= 0 {
		r.errorf("%sに、処理期間 %v の観測がありません: %s", what, asked, path)
		return
	}
	r.errorf("%sが処理期間外です: %s\n       ファイル %v\n       処理期間 %v", what, path, file, asked)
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

func (j *Job) checkCorrection(r *report, in *input, path string, period span) {
	s, ok, err := correctionSpan(path, j.Config.RTCMOpt, period.start)
	switch {
	case err != nil:
		r.errorf("%sが読めません: %s: %v", kindName[in.kind], path, err)
		return
	case !ok:
		r.errorf("%sに補正がありません: %s", kindName[in.kind], path)
		return
	}
	if len(in.files) == 1 { // 時刻ごとに切り替えるファイルは、それぞれが一部だけを覆う
		r.overlap(kindName[in.kind], path, s, s.extend(maxCorrectionAge), period)
	}
	r.checkName(kindName[in.kind], path, filepath.Base(path), period)
}

// loadConfigFiles は、設定で指定されたファイルを読む。DCB などを biases に入れたら true を返す。
func (j *Job) loadConfigFiles(r *report, d *data, biases *navstore.Biases, haveBIA, haveFCB bool, period span) (biased bool) {
	read := func(what, path string, f func(io.Reader) error) bool {
		if path == "" {
			return false
		}
		for _, p := range replacePeriod(path, period.start, period.end) {
			for _, p := range expand(p) {
				if err := parse(p, f); err != nil {
					r.errorf("%sが読めません: %s: %v", what, p, err)
				}
			}
		}
		return true
	}
	f := &j.Config.Files
	var tec model.TECMaps
	if read("IONEXファイル", f.Iono, tec.Read) {
		d.ref.TEC = &tec
		if a, b, ok := tec.Span(); ok {
			r.overlap("IONEXファイル", f.Iono, span{a, b}, span{a, b}, period)
		} else {
			r.errorf("IONEXファイルに値がありません: %s", f.Iono)
		}
	}
	var erp model.EarthRotation
	if read("ERPファイル", f.EOP, erp.Read) {
		if a, b, ok := erp.Span(); ok {
			r.overlap("ERPファイル", f.EOP, span{a, b}, span{a, b}, period)
		} else {
			r.errorf("ERPファイルに値がありません: %s", f.EOP)
		}
	}
	if j.Config.Mode != config.Single {
		d.ref.Station = j.Station
		if d.ref.Station == "" {
			d.ref.Station = d.station[0].Name
		}
		d.ref.ERP = &erp
		ocean := func(dst **model.OceanLoading, station string) {
			read("海洋荷重ファイル", f.BLQ, func(f io.Reader) (err error) {
				*dst, err = model.ReadBLQ(f, station)
				return err
			})
			if f.BLQ != "" && *dst == nil && j.Config.Tide == config.TideOcean {
				r.warnf("海洋荷重ファイルに観測点 %q がないため、海洋荷重を補正しません: %s", station, f.BLQ)
			}
		}
		ocean(&d.ref.Ocean, d.ref.Station)
		if j.Config.Mode.Relative() {
			ocean(&d.ref.Base.Ocean, d.station[1].Name)
		}
		j.loadAntennas(r, d, read)
	}
	read("仰角マスクファイル", f.Mask, func(f io.Reader) (err error) {
		d.ref.Mask, err = quality.ReadMask(f, j.Config.MaskObj)
		return err
	})
	read("衛星除外ファイル", f.ExclSats, func(f io.Reader) (err error) {
		d.ref.Exclusions, err = quality.ReadExclusions(f)
		return err
	})
	biased = read("DCBファイル", f.DCB, func(f io.Reader) error { return bias.ReadDCB(f, biases) })
	if !haveBIA { // 入力で指定したファイルを優先する
		biased = read(kindName[kindBIA], f.BIA, func(f io.Reader) error { _, err := bias.ReadSINEX(f, biases); return err }) || biased
	}
	if !haveFCB {
		biased = read(kindName[kindFCB], f.FCB, func(f io.Reader) error { return bias.ReadFCB(f, biases) }) || biased
	}
	if m, path := j.Config.GeoidModel(); m != coord.GeoidEmbedded {
		g, c, err := coord.OpenGeoid(m, path)
		if err != nil {
			r.errorf("ジオイドファイルが読めません: %s: %v", path, err)
		}
		d.geoid, d.geoidFile = g, c
	}
	return biased
}

// loadAntennas は、衛星と受信機のアンテナを選ぶ。
func (j *Job) loadAntennas(r *report, d *data, read func(what, path string, f func(io.Reader) error) bool) {
	load := func(what, path string) (list model.Antennas) {
		read(what, path, func(f io.Reader) error {
			l, err := model.ReadAntennas(f)
			list = append(list, l...)
			return err
		})
		return list
	}
	f, first := &j.Config.Files, d.obs[0].Time
	sats := load("衛星アンテナファイル", f.SatAnt)
	d.ref.Antennas = new(ephem.Antennas)
	missing := 0
	for i := range d.ref.Antennas {
		if s := gnss.Sat(i); s.Valid() && j.Config.Systems.Has(s.System()) {
			d.ref.Antennas[i] = sats.Satellite(s, first)
		}
	}
	seen := map[gnss.Sat]bool{}
	for i := range d.obs {
		if s := d.obs[i].Sat; !seen[s] {
			if seen[s] = true; j.Config.Systems.Has(s.System()) && d.ref.Antennas[s] == nil {
				missing++
			}
		}
	}
	if missing > 0 && (f.SatAnt != "" || j.Config.Mode.PPP()) {
		r.warnf("衛星アンテナの情報が %d 機分ありません。信号の選択と補正が正しくならないことがあります: %s", missing, f.SatAnt)
	}

	rcvs := sats
	if f.RcvAnt != f.SatAnt {
		rcvs = load("受信アンテナファイル", f.RcvAnt)
	}
	d.ref.Receiver, d.ref.Delta = j.receiver(r, rcvs, d, 0)
	if j.Config.Mode.Relative() {
		d.ref.Base.Receiver, d.ref.Base.Delta = j.receiver(r, rcvs, d, 1)
	}
}

// receiver は、局 site(0:ローバー、1:基準局)の受信機のアンテナとその偏心を選ぶ。
func (j *Job) receiver(r *report, list model.Antennas, d *data, site int) (ant *model.Antenna, delta coord.ENU) {
	a := &j.Config.Antenna[site]
	name, sta := a.Type, &d.station[site]
	delta = a.Delta
	if name == "*" { // 観測ファイルの見出しに従う
		name = sta.Antenna
		if !sta.DeltaECEF {
			delta = coord.ENU(sta.Delta)
		} else if sta.Pos.Norm() > 0 {
			delta = sta.Pos.Geodetic().ToENU(coord.ECEF(sta.Delta))
		}
	}
	if name == "" {
		return nil, delta
	}
	if ant = list.Receiver(name); ant == nil {
		r.warnf("受信機のアンテナ %q がないため、位相特性を補正しません: %s", strings.TrimSpace(name), j.Config.Files.RcvAnt)
	}
	return ant, delta
}
