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
	NameBIA = "BIAS-SINEXファイル"
	NameFCB = "FCBファイル"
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
		r.Errorf("%sがありません: %s", what, path)
		return false
	}
	if err == nil {
		defer f.Close()
		_, err = f.Read(make([]byte, 1))
		if err == io.EOF {
			r.Errorf("%sが空です: %s", what, path)
			return false
		}
	}
	if err != nil {
		r.Errorf("%sが読めません: %s: %v", what, path, errors.Unwrap(err))
		return false
	}
	return true
}

type configFile struct{ what, path string }

// configFiles は、設定で指定された入力ファイルを返す。
func configFiles(c *config.Config) []configFile {
	f := &c.Files
	list := []configFile{
		{"衛星アンテナファイル", f.SatAnt}, {"受信アンテナファイル", f.RcvAnt}, {"観測点の位置のファイル", f.StaPos},
		{"IONEXファイル", f.Iono}, {"DCBファイル", f.DCB}, {"ERPファイル", f.EOP}, {"海洋荷重ファイル", f.BLQ},
		{NameFCB, f.FCB}, {NameBIA, f.BIA}, {"仰角マスクファイル", f.Mask}, {"衛星除外ファイル", f.ExclSats},
	}
	if m, path := c.GeoidModel(); m != coord.GeoidEmbedded {
		list = append(list, configFile{"ジオイドファイル", path})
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
				r.Errorf("%sがありません: %s", f.what, p)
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
				l.Report.Errorf("%sが読めません: %s: %v", what, p, err)
			}
		}
	}
	return true
}

// Biases は、DCB、BIAS-SINEX、FCB を b に加える。1つも指定が無ければ false を返す。
func (l *Loader) Biases(b *navstore.Biases) bool {
	f := &l.Config.Files
	ok := l.read("DCBファイル", f.DCB, func(f io.Reader) error { return bias.ReadDCB(f, b) })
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
	if l.read("IONEXファイル", f.Iono, tec.Read) {
		d.Ref.TEC = &tec
		if a, b, ok := tec.Span(); ok {
			l.Report.Overlap("IONEXファイル", f.Iono, Span{a, b}, Span{a, b}, l.Period)
		} else {
			l.Report.Errorf("IONEXファイルに値がありません: %s", f.Iono)
		}
	}
	var erp model.EarthRotation
	if l.read("ERPファイル", f.EOP, erp.Read) {
		if a, b, ok := erp.Span(); ok {
			l.Report.Overlap("ERPファイル", f.EOP, Span{a, b}, Span{a, b}, l.Period)
		} else {
			l.Report.Errorf("ERPファイルに値がありません: %s", f.EOP)
		}
	}
	if l.Config.Mode != config.Single {
		if d.Ref.Station = l.Station; d.Ref.Station == "" {
			d.Ref.Station = l.Sites[0].Name
		}
		d.Ref.ERP = &erp
		ocean := func(dst **model.OceanLoading, station string) {
			l.read("海洋荷重ファイル", f.BLQ, func(f io.Reader) (err error) {
				*dst, err = model.ReadBLQ(f, station)
				return err
			})
			if f.BLQ != "" && *dst == nil && l.Config.Tide == config.TideOcean {
				l.Report.Warnf("海洋荷重ファイルに観測点 %q がないため、海洋荷重を補正しません: %s", station, f.BLQ)
			}
		}
		ocean(&d.Ref.Ocean, d.Ref.Station)
		if l.Config.Mode.Relative() {
			ocean(&d.Ref.Base.Ocean, l.Sites[1].Name)
		}
		l.antennas(d)
	}
	l.read("仰角マスクファイル", f.Mask, func(f io.Reader) (err error) {
		d.Ref.Mask, err = quality.ReadMask(f, l.Config.MaskObj)
		return err
	})
	l.read("衛星除外ファイル", f.ExclSats, func(f io.Reader) (err error) {
		d.Ref.Exclusions, err = quality.ReadExclusions(f)
		return err
	})
	if m, path := l.Config.GeoidModel(); m != coord.GeoidEmbedded {
		g, c, err := coord.OpenGeoid(m, path)
		if err != nil {
			l.Report.Errorf("ジオイドファイルが読めません: %s: %v", path, err)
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
	sats := load("衛星アンテナファイル", f.SatAnt)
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
		l.Report.Warnf("衛星アンテナの情報が %d 機分ありません。信号の選択と補正が正しくならないことがあります: %s", missing, f.SatAnt)
	}

	rcvs := sats
	if f.RcvAnt != f.SatAnt {
		rcvs = load("受信アンテナファイル", f.RcvAnt)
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
		l.Report.Warnf("受信機のアンテナ %q がないため、位相特性を補正しません: %s", strings.TrimSpace(name), l.Config.Files.RcvAnt)
	}
	return ant, delta
}
