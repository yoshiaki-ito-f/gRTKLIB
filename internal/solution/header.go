package solution

import (
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
)

type label struct {
	name  string
	width int
}

var (
	labelsLLH = []label{{"latitude(deg)", 14}, {"longitude(deg)", 14}, {"height(m)", 10}, {"Q", 3}, {"ns", 3},
		{"sdn(m)", 8}, {"sde(m)", 8}, {"sdu(m)", 8}, {"sdne(m)", 8}, {"sdeu(m)", 8}, {"sdun(m)", 8}, {"age(s)", 6}, {"ratio", 6}}
	// 度分秒のときだけ最後の共分散の名前が違うのは MALIB のとおり。中身は同じ。
	labelsDMS = []label{{"latitude(d'\")", 16}, {"longitude(d'\")", 16}, {"height(m)", 10}, {"Q", 3}, {"ns", 3},
		{"sdn(m)", 8}, {"sde(m)", 8}, {"sdu(m)", 8}, {"sdne(m)", 8}, {"sdeu(m)", 8}, {"sdue(m)", 8}, {"age(s)", 6}, {"ratio", 6}}
	labelsXYZ = []label{{"x-ecef(m)", 14}, {"y-ecef(m)", 14}, {"z-ecef(m)", 14}, {"Q", 3}, {"ns", 3},
		{"sdx(m)", 8}, {"sdy(m)", 8}, {"sdz(m)", 8}, {"sdxy(m)", 8}, {"sdyz(m)", 8}, {"sdzx(m)", 8}, {"age(s)", 6}, {"ratio", 6}}
	labelsENU = []label{{"e-baseline(m)", 14}, {"n-baseline(m)", 14}, {"u-baseline(m)", 14}, {"Q", 3}, {"ns", 3},
		{"sde(m)", 8}, {"sdn(m)", 8}, {"sdu(m)", 8}, {"sden(m)", 8}, {"sdnu(m)", 8}, {"sdue(m)", 8}, {"age(s)", 6}, {"ratio", 6}}
	labelsVelLLH = []label{{"vn(m/s)", 10}, {"ve(m/s)", 10}, {"vu(m/s)", 10}, {"sdvn", 9}, {"sdve", 8}, {"sdvu", 8}, {"sdvne", 8}, {"sdveu", 8}, {"sdvun", 8}}
	labelsVelXYZ = []label{{"vx(m/s)", 10}, {"vy(m/s)", 10}, {"vz(m/s)", 10}, {"sdvx", 9}, {"sdvy", 8}, {"sdvz", 8}, {"sdvxy", 8}, {"sdvyz", 8}, {"sdvzx", 8}}
)

// AppendHeader は解の見出しを書く。NMEA では何も書かない。
func (w *Writer) AppendHeader(b []byte) []byte {
	o := &w.opt
	l := line{b, o.Separator()}
	var first string
	var labels, vel []label
	switch o.Format {
	case config.FormatLLH:
		first, labels, vel = "lat/lon/height=WGS84/ellipsoidal", labelsLLH, labelsVelLLH
		if o.Geodetic {
			first = "lat/lon/height=WGS84/geodetic"
		}
		if o.DMS {
			labels = labelsDMS
		}
	case config.FormatXYZ:
		first, labels, vel = "x/y/z-ecef=WGS84", labelsXYZ, labelsVelXYZ
	case config.FormatENU:
		first, labels = "e/n/u-baseline=WGS84", labelsENU
	default:
		return b
	}
	if o.Header {
		l.str("% (").str(first).str(",Q=1:fix,2:float,3:sbas,4:dgps,5:single,6:ppp,ns=# of satellites)\r\n")
	}
	l.str("%  ")
	start := len(l.b)
	l.str([...]string{"GPST", "UTC", "JST"}[o.TimeSys])
	width := 9 + w.digits()
	if o.Calendar {
		width += 8
	}
	for len(l.b) < start+width {
		l.str(" ")
	}
	for _, x := range labels {
		l.ss(x.name, x.width)
	}
	if o.Velocity {
		for _, x := range vel {
			l.ss(x.name, x.width)
		}
	}
	return l.str("\r\n").b
}

// AppendBase は、見出しに書く基準局の位置を書く。区切り文字の設定が空のときに
// 何も挟まないのは MALIB のとおり。
func (w *Writer) AppendBase(b []byte, r coord.ECEF) []byte {
	l := line{b, w.opt.Sep}
	switch w.opt.Format {
	case config.FormatLLH, config.FormatENU:
		g := r.Geodetic()
		lat, lon := coord.ToDeg(g.Lat), coord.ToDeg(g.Lon)
		if w.opt.DMS {
			d, e := coord.ToDMS(lat, 5), coord.ToDMS(lon, 5)
			l.f(d.Deg, 3, 0).str(l.sep).z(d.Min, 2, 0).str(l.sep).z(d.Sec, 8, 5)
			l.sf(e.Deg, 4, 0).str(l.sep).z(e.Min, 2, 0).str(l.sep).z(e.Sec, 8, 5)
		} else {
			l.f(lat, 13, 9).sf(lon, 14, 9)
		}
		l.sf(g.H, 10, 4)
	case config.FormatXYZ:
		l.f(r[0], 14, 4).sf(r[1], 14, 4).sf(r[2], 14, 4)
	}
	return l.b
}

func onOff(b bool) string {
	if b {
		return "on"
	}
	return "off"
}

func systemNames(s gnss.System) string {
	var b strings.Builder
	for _, x := range gnss.Systems {
		if s.Has(x) {
			b.WriteString(" " + x.String())
		}
	}
	return b.String()
}

// AppendOptions は処理条件の見出し(out-outopt)を書く。
func AppendOptions(b []byte, c *config.Config) []byte {
	l := line{b: b}
	item := func(name, v string) { // 名前は幅 11
		l.str("% ").str(name).str(strings.Repeat(" ", max(11-len(name), 0))).str(":").str(v).str("\r\n")
	}
	num := func(v float64, prec int) string { n := line{}; return string(n.f(v, 0, prec).b) }
	// 選んだ値の名前は、設定ファイルでの名前をそのまま使う項目。
	named := func(name, opt string) { v, _ := c.Get(opt); item(name, " "+v) }

	item("pos mode", " "+[...]string{"Single", "DGPS", "Kinematic", "Static", "Moving-Base", "Fixed",
		"PPP Kinematic", "PPP Static", "PPP Fixed"}[c.Mode])
	if c.Mode > config.Single {
		item("freqs", " "+[...]string{"L1", "L1+2", "L1+2+3", "L1+2+3+4", "L1+2+3+4+5"}[c.NumFreq-1])
		item("solution", " "+[...]string{"Forward", "Backward", "Combined"}[c.Direction])
	}
	item("elev mask", " "+num(coord.ToDeg(c.ElMask), 1)+" deg")
	if c.Mode > config.Single {
		item("dynamics", " "+[...]string{"off", "dyna", "ins"}[c.Dynamics])
		item("tidecorr", " "+onOff(c.Tide != config.TideOff))
	}
	item("ionos opt", " "+[...]string{"OFF", "Broadcast", "SBAS", "Iono-Free LC", "Estimate TEC", "IONEX TEC", "QZSS Broadcast"}[c.Iono])
	item("tropo opt", " "+[...]string{"OFF", "Saastamoinen", "SBAS", "Estimate ZTD", "Estimate ZTD+Grad"}[c.Trop])
	item("ephemeris", " "+[...]string{"Broadcast", "Precise", "Broadcast+SBAS", "Broadcast+SSR APC", "Broadcast+SSR CoM"}[c.Eph])
	item("navi sys", systemNames(c.Systems))
	item("ar sys", systemNames(c.AR.Systems))
	if c.Mode >= config.Kinematic {
		item("amb res", " "+[...]string{"OFF", "Continuous", "Instantaneous", "Fix and Hold"}[c.AR.Mode])
		if c.AR.Mode != config.AROff {
			item("car", " "+onOff(c.AR.Cascade))
			if c.AR.Cascade {
				item("val thres", " "+num(c.AR.CascadeThr[0], 1)+", "+num(c.AR.CascadeThr[1], 1))
			} else {
				item("val thres", " "+num(c.AR.Ratio, 1))
			}
		}
		named("siggpsIIR-M", "pos2-siggpsIIR-M")
		named("siggpsIIF", "pos2-siggpsIIF")
		named("siggpsIIIA", "pos2-siggpsIIIA")
		named("siggal", "pos2-siggal")
		named("sigqzs1_2", "pos2-sigqzs1_2")
		named("sigqzs2A", "pos2-sigqzs2A")
		named("sigqzs3", "pos2-sigqzs3")
		named("sigbds2", "pos2-sigbds2")
		named("sigbds3", "pos2-sigbds3") // MALIB は B1C-B2a のとき配列の外を読む
	}
	if c.Mode == config.MovingBase && c.BaseLen > 0 {
		item("baseline", " "+num(c.BaseLen, 4)+" "+num(c.BaseSig, 4)+" m")
	}
	for i := range c.Antenna {
		if c.Mode == config.Single || (i == 1 && c.Mode.PPP()) {
			continue
		}
		a := &c.Antenna[i]
		l.str("% antenna").d(i+1, 1).str("   : ").str(a.Type).str(strings.Repeat(" ", max(21-len(a.Type), 0)))
		l.str(" (").f(a.Delta[0], 7, 4).str(" ").f(a.Delta[1], 7, 4).str(" ").f(a.Delta[2], 7, 4).str(")\r\n")
	}
	return l.b
}
