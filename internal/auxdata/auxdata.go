// Package auxdata は、設定で指定された補助のファイル(アンテナ、海洋荷重、バイアスなど)を調べて読む。
// 後処理とリアルタイム処理が同じものを使う。
package auxdata

import (
	"errors"
	"io"
	"os"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/bias"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/ephem"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/model"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/paths"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/quality"
)

// 種類の表示名。
const (
	NameBIA = "BIAS-SINEX file"
	NameFCB = "FCB file"
)

// Parse は、ファイルを開いて f で読む。
func Parse(path string, f func(io.Reader) error) error {
	fp, err := os.Open(path)
	if err != nil {
		return err
	}
	defer fp.Close()
	return f(fp)
}

// CheckFile は、ファイルが読めて空でないことを確かめる。
func (r *Report) CheckFile(what, path string) bool {
	f, err := os.Open(path)
	if errors.Is(err, os.ErrNotExist) {
		r.Errorf("%s not found: %s", what, path)
		return false
	}
	if err == nil {
		defer f.Close()
		_, err = f.Read(make([]byte, 1))
		if err == io.EOF {
			r.Errorf("%s is empty: %s", what, path)
			return false
		}
	}
	if err != nil {
		r.Errorf("cannot read %s: %s: %v", what, path, errors.Unwrap(err))
		return false
	}
	return true
}

type configFile struct{ what, path string }

// configFiles は、設定で指定された入力ファイルを返す。
func configFiles(c *config.Config) []configFile {
	f := &c.Files
	list := []configFile{
		{"satellite antenna file", f.SatAnt}, {"receiver antenna file", f.RcvAnt}, {"station position file", f.StaPos},
		{"IONEX file", f.Iono}, {"DCB file", f.DCB}, {"ERP file", f.EOP}, {"ocean loading file", f.BLQ},
		{NameFCB, f.FCB}, {NameBIA, f.BIA}, {"elevation mask file", f.Mask}, {"excluded satellites file", f.ExclSats},
	}
	if m, path := c.GeoidModel(); m != coord.GeoidEmbedded {
		list = append(list, configFile{"geoid file", path})
	}
	return list
}

// CheckConfigFiles は、設定で指定されたファイルがあることを確かめる。期間が決まっていなければ、
// 日付の記号を使ったファイルは調べない。
func CheckConfigFiles(c *config.Config, r *Report, period Span) {
	for _, f := range configFiles(c) {
		if f.path == "" {
			continue
		}
		for _, p := range paths.ReplacePeriod(f.path, period.Start, period.End) {
			if strings.Contains(p, "%") {
				continue
			}
			files := paths.Expand(p)
			if len(files) == 0 {
				r.Errorf("%s not found: %s", f.what, p)
			}
			for _, p := range files {
				r.CheckFile(f.what, p)
			}
		}
	}
}

// Data は、読んだ内容。
type Data struct {
	Ref       engine.Reference // 位置は入れない
	Geoid     coord.Geoid      // nil なら内蔵のモデル
	geoidFile io.Closer
}

// Close は、開いたままのファイルを閉じる。
func (d *Data) Close() {
	if d.geoidFile != nil {
		d.geoidFile.Close()
	}
}

// Loader は、読み方の指定。
type Loader struct {
	Config  *config.Config
	Report  *Report
	Period  Span
	Epoch   gtime.Time      // アンテナを選ぶ時刻
	Station string          // 観測点の名前
	Sites   [2]gnss.Station // 観測データで分かった、ローバーと基準局の情報
	// Observed は、観測のある衛星。アンテナの情報が無い衛星を知らせるために使う。
	Observed []gnss.Sat
	// SkipBIA と SkipFCB は、別に読んだので設定のファイルを使わないこと。
	SkipBIA, SkipFCB bool
}

// read は、ファイルを f で読む。指定が無ければ false を返す。
func (l *Loader) read(what, path string, f func(io.Reader) error) bool {
	if path == "" {
		return false
	}
	for _, p := range paths.ReplacePeriod(path, l.Period.Start, l.Period.End) {
		for _, p := range paths.Expand(p) {
			if err := Parse(p, f); err != nil {
				l.Report.Errorf("cannot read %s: %s: %v", what, p, err)
			}
		}
	}
	return true
}

// Biases は、DCB、BIAS-SINEX、FCB を b に加える。1つも指定が無ければ false を返す。
func (l *Loader) Biases(b *navstore.Biases) bool {
	f := &l.Config.Files
	ok := l.read("DCB file", f.DCB, func(f io.Reader) error { return bias.ReadDCB(f, b) })
	if !l.SkipBIA {
		ok = l.read(NameBIA, f.BIA, func(f io.Reader) error { _, err := bias.ReadSINEX(f, b); return err }) || ok
	}
	if !l.SkipFCB {
		ok = l.read(NameFCB, f.FCB, func(f io.Reader) error { return bias.ReadFCB(f, b) }) || ok
	}
	return ok
}

// Load は、バイアスを除くファイルを読む。
func (l *Loader) Load() *Data {
	d := new(Data)
	f := &l.Config.Files
	var tec model.TECMaps
	if l.read("IONEX file", f.Iono, tec.Read) {
		d.Ref.TEC = &tec
		if a, b, ok := tec.Span(); ok {
			l.Report.Overlap("IONEX file", f.Iono, Span{a, b}, Span{a, b}, l.Period)
		} else {
			l.Report.Errorf("IONEX file has no data: %s", f.Iono)
		}
	}
	var erp model.EarthRotation
	if l.read("ERP file", f.EOP, erp.Read) {
		if a, b, ok := erp.Span(); ok {
			l.Report.Overlap("ERP file", f.EOP, Span{a, b}, Span{a, b}, l.Period)
		} else {
			l.Report.Errorf("ERP file has no data: %s", f.EOP)
		}
	}
	if l.Config.Mode != config.Single {
		if d.Ref.Station = l.Station; d.Ref.Station == "" {
			d.Ref.Station = l.Sites[0].Name
		}
		d.Ref.ERP = &erp
		ocean := func(dst **model.OceanLoading, station string) {
			l.read("ocean loading file", f.BLQ, func(f io.Reader) (err error) {
				*dst, err = model.ReadBLQ(f, station)
				return err
			})
			if f.BLQ != "" && *dst == nil && l.Config.Tide == config.TideOcean {
				l.Report.Warnf("station %q is not in the ocean loading file, so ocean loading is not corrected: %s", station, f.BLQ)
			}
		}
		ocean(&d.Ref.Ocean, d.Ref.Station)
		if l.Config.Mode.Relative() {
			ocean(&d.Ref.Base.Ocean, l.Sites[1].Name)
		}
		l.antennas(d)
	}
	l.read("elevation mask file", f.Mask, func(f io.Reader) (err error) {
		d.Ref.Mask, err = quality.ReadMask(f, l.Config.MaskObj)
		return err
	})
	l.read("excluded satellites file", f.ExclSats, func(f io.Reader) (err error) {
		d.Ref.Exclusions, err = quality.ReadExclusions(f)
		return err
	})
	if m, path := l.Config.GeoidModel(); m != coord.GeoidEmbedded {
		g, c, err := coord.OpenGeoid(m, path)
		if err != nil {
			l.Report.Errorf("cannot read geoid file: %s: %v", path, err)
		}
		d.Geoid, d.geoidFile = g, c
	}
	return d
}

// antennas は、衛星と受信機のアンテナを選ぶ。
func (l *Loader) antennas(d *Data) {
	load := func(what, path string) (list model.Antennas) {
		l.read(what, path, func(f io.Reader) error {
			a, err := model.ReadAntennas(f)
			list = append(list, a...)
			return err
		})
		return list
	}
	f := &l.Config.Files
	sats := load("satellite antenna file", f.SatAnt)
	d.Ref.Antennas = new(ephem.Antennas)
	missing := 0
	for i := range d.Ref.Antennas {
		if s := gnss.Sat(i); s.Valid() && l.Config.Systems.Has(s.System()) {
			d.Ref.Antennas[i] = sats.Satellite(s, l.Epoch)
		}
	}
	for _, s := range l.Observed {
		if l.Config.Systems.Has(s.System()) && d.Ref.Antennas[s] == nil {
			missing++
		}
	}
	if missing > 0 && (f.SatAnt != "" || l.Config.Mode.PPP()) {
		l.Report.Warnf("antenna data is missing for %d satellites; signal selection and corrections may be wrong: %s", missing, f.SatAnt)
	}

	rcvs := sats
	if f.RcvAnt != f.SatAnt {
		rcvs = load("receiver antenna file", f.RcvAnt)
	}
	d.Ref.Receiver, d.Ref.Delta = l.receiver(rcvs, 0)
	if l.Config.Mode.Relative() {
		d.Ref.Base.Receiver, d.Ref.Base.Delta = l.receiver(rcvs, 1)
	}
}

// receiver は、局 site(0:ローバー、1:基準局)の受信機のアンテナとその偏心を選ぶ。
func (l *Loader) receiver(list model.Antennas, site int) (ant *model.Antenna, delta coord.ENU) {
	a := &l.Config.Antenna[site]
	name, sta := a.Type, &l.Sites[site]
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
		l.Report.Warnf("receiver antenna %q not found, so its phase center variation is not corrected: %s", strings.TrimSpace(name), l.Config.Files.RcvAnt)
	}
	return ant, delta
}
