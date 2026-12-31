package rinex

import (
	"bytes"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/column"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
)

// maxTypes は、1つの系の観測コードの数の上限。
const maxTypes = 63

// maxHeaderLines は、種類が分からないまま読む見出しの行数の上限。
const maxHeaderLines = 1024

// header は見出しを読む。最後まで読めなければ false。
func (d *decoder) header() bool {
	d.ver, d.kind, d.sys = 210, ' ', gnss.GPS
	for n := 0; ; {
		b, ok := d.sc.next()
		if !ok {
			return false
		}
		if len(b) < 60 {
			continue
		}
		label := string(b[60:])
		switch {
		case strings.Contains(label, "RINEX VERSION / TYPE"):
			d.version(b)
			if d.kind == 'O' {
				d.out.Station = gnss.Station{}
			}
			continue
		case strings.Contains(label, "PGM / RUN BY / DATE"), strings.Contains(label, "COMMENT"):
			continue
		case strings.Contains(label, "END OF HEADER"):
			return true
		}
		switch d.kind {
		case 'O':
			d.obsHeader(b, label)
		case 'N', 'J', 'L':
			d.navHeader(b, label)
		case ' ':
			if n++; n >= maxHeaderLines {
				return false
			}
		}
	}
}

func (d *decoder) version(b []byte) {
	d.ver = column.ToInt(column.Float(b, 0, 9) * 100)
	kindAt, sysAt := 20, 40
	if d.ver >= 304 && b[21] == 'C' { // 3.04 以降の時計ファイル
		kindAt, sysAt = 21, 42
	}
	d.kind = b[kindAt]
	d.scale = gpsTime
	switch c := b[sysAt]; c {
	case ' ':
		d.sys = gnss.GPS
	case 'M':
		d.sys = gnss.NoSystem
	default:
		if i := strings.IndexByte(sysLetters, c); i >= 0 {
			d.sys = letterSystems[i]
		}
		if c == 'R' {
			d.scale = utcTime
		}
	}
}

// obsHeader は観測ファイルの見出しの1行を読む。
func (d *decoder) obsHeader(b []byte, label string) {
	is := func(s string) bool { return strings.Contains(label, s) }
	sta := &d.out.Station
	switch {
	case is("MARKER NAME"):
		sta.Name = column.Text(b, 0, 60)
	case is("MARKER NUMBER"):
		sta.Marker = column.Text(b, 0, 20)
	case is("REC # / TYPE / VERS"):
		sta.ReceiverSerial, sta.Receiver, sta.ReceiverVersion = column.Text(b, 0, 20), column.Text(b, 20, 20), column.Text(b, 40, 20)
	case is("ANT # / TYPE"):
		sta.AntennaSerial, sta.Antenna = column.Text(b, 0, 20), column.Text(b, 20, 20)
	case is("APPROX POSITION XYZ"):
		for i := range sta.Pos {
			sta.Pos[i] = column.Float(b, 14*i, 14)
		}
	case is("ANTENNA: DELTA H/E/N"):
		sta.Delta = [3]float64{column.Float(b, 14, 14), column.Float(b, 28, 14), column.Float(b, 0, 14)}
	case is("SYS / # / OBS TYPES"):
		d.obsTypes(b)
	case is("# / TYPES OF OBSERV"):
		d.obsTypes2(b)
	case is("TIME OF FIRST OBS"):
		switch string(column.Bytes(b, 48, 3)) {
		case "GLO":
			d.scale = utcTime
		case "GPS", "GAL", "QZS", "BDT", "IRN":
			d.scale = gpsTime
		}
	case is("GLONASS SLOT / FRQ #"):
		for i := 0; i < 8; i++ {
			if f := column.Bytes(b, 4+7*i, 1); len(f) == 0 || f[0] != 'R' {
				continue
			}
			slot, fcn := column.Int(b, 5+7*i, 2), column.Int(b, 8+7*i, 2)
			if slot >= 1 && slot <= len(d.out.Nav.Params.GLOChannel) && fcn >= gnss.MinGLOFCN && fcn <= gnss.MaxGLOFCN {
				d.out.Nav.Params.GLOChannel[slot-1] = fcn + 8
			}
		}
	case is("GLONASS COD/PHS/BIS"):
		for i := range sta.GLOBias {
			sta.GLOBias[i] = column.Float(b, 5+13*i, 8)
		}
	case is("LEAP SECONDS"):
		leapSeconds(b, &d.out.Nav.Params)
	}
}

func leapSeconds(b []byte, p *navstore.Params) {
	u := &p.UTC.GPS
	u[4], u[7], u[5], u[6] = column.Float(b, 0, 6), column.Float(b, 6, 6), column.Float(b, 12, 6), column.Float(b, 18, 6)
}

// 版3の観測コードに追尾の種類が無いときに補う文字。周波数番号 1、2、5、6、7、8、9 の順。
var defaultAttr = [len(sysLetters)]string{
	"CWX    ", "CCXX X ", "C XXXX ", "CXXX   ", "C X    ", "XIXIIX ", "  A   A",
}

// obsTypes は版3と4の観測コードを読む。
func (d *decoder) obsTypes(b []byte) {
	s := bytes.IndexByte([]byte(sysLetters), b[0])
	if s < 0 {
		return
	}
	n := column.Int(b, 3, 3)
	var types []string
	for j, k := 0, 7; j < n; j, k = j+1, k+4 {
		if k > 58 {
			var ok bool
			if b, ok = d.sc.next(); !ok {
				break
			}
			k = 7
		}
		if len(types) >= maxTypes {
			continue
		}
		t := column.Text(b, k, 3)
		if len(t) >= 2 {
			if letterSystems[s] == gnss.BeiDou && d.ver == 302 && t[1] == '1' { // 3.02 の B1 は 3.03 以降の 2
				t = t[:1] + "2" + t[2:]
			}
			if p := strings.IndexByte("1256789", t[1]); len(t) == 2 && p >= 0 {
				t += defaultAttr[s][p : p+1]
			}
		}
		types = append(types, t)
	}
	d.types[s] = types
}

// obsTypes2 は版2の観測コードを読み、版3のコードに直す。
func (d *decoder) obsTypes2(b []byte) {
	n := column.Int(b, 0, 6)
	var types [len(sysLetters)][]string
	for i, j := 0, 10; i < n; i, j = i+1, j+6 {
		if j > 58 {
			var ok bool
			if b, ok = d.sc.next(); !ok {
				break
			}
			j = 10
		}
		if len(types[0]) >= maxTypes {
			continue
		}
		t := column.Text(b, j, 2)
		for s := range types {
			types[s] = append(types[s], convertType(d.ver, letterSystems[s], t))
		}
	}
	types[systemIndex(gnss.NavIC)] = nil // 版2に NavIC は無い
	d.types = types
}

// convertType は、版2の観測コードを版3のコードに直す。対応が無ければ空文字列。
//
// MALIB は版2.11までの L1、D1、S1 を GPS では 1W、GLONASS では 1P とみなす。
// 版の比較(ver<2.12)が、100倍した整数の版に対して書かれているためで、
// 結果をそろえるため、同じ扱いにする。
func convertType(ver int, sys gnss.System, t string) string {
	if len(t) != 2 {
		return ""
	}
	switch t {
	case "P1":
		return lookup(sys, 'C', "G1W R1P")
	case "P2":
		return lookup(sys, 'C', "G2W R2P")
	case "C1":
		if ver >= 212 {
			return ""
		}
		return lookup(sys, 'C', "G1C R1C E1X J1C S1C")
	case "C2":
		if ver >= 212 {
			return lookup(sys, 'C', "G2W R2C J2X C2X")
		}
		return lookup(sys, 'C', "G2X R2C J2X C2X")
	}
	switch t[1] {
	case 'A':
		return lookup(sys, t[0], "G1C R1C J1C S1C")
	case 'B':
		return lookup(sys, t[0], "G1X J1X")
	case 'C':
		return lookup(sys, t[0], "G2X J2X")
	case 'D':
		return lookup(sys, t[0], "R2C")
	case '1':
		return lookup(sys, t[0], "G1W R1P E1X C2X")
	case '2':
		return lookup(sys, t[0], "G2W R2P J2X C2X")
	case '5':
		return lookup(sys, t[0], "G5X E5X J5X S5X")
	case '6':
		return lookup(sys, t[0], "E6X J6X C6X")
	case '7':
		return lookup(sys, t[0], "E7X C7X")
	case '8':
		return lookup(sys, t[0], "E8X")
	}
	return ""
}

// lookup は、"G1W R1P" のような表から系に合う信号を選び、種類の文字を付けて返す。
func lookup(sys gnss.System, kind byte, table string) string {
	letter := sysLetters[systemIndex(sys)]
	for ; len(table) >= 3; table = strings.TrimPrefix(table[3:], " ") {
		if table[0] == letter {
			return string([]byte{kind, table[1], table[2]})
		}
	}
	return ""
}

// navHeader は航法ファイルの見出しの1行を読む。
func (d *decoder) navHeader(b []byte, label string) {
	is := func(s string) bool { return strings.Contains(label, s) }
	p := &d.out.Nav.Params
	four := func(v []float64, at int) {
		for i := range 4 {
			v[i] = column.Float(b, at+12*i, 12)
		}
	}
	switch {
	case is("ION ALPHA"):
		four(p.Iono.GPS[:4], 2)
	case is("ION BETA"):
		four(p.Iono.GPS[4:], 2)
	case is("DELTA-UTC: A0,A1,T,W"):
		u := &p.UTC.GPS
		u[0], u[1], u[2], u[3] = column.Float(b, 3, 19), column.Float(b, 22, 19), column.Float(b, 41, 9), column.Float(b, 50, 9)
	case is("IONOSPHERIC CORR"):
		switch key := string(b[:4]); {
		case key == "GPSA":
			four(p.Iono.GPS[:4], 5)
		case key == "GPSB":
			four(p.Iono.GPS[4:], 5)
		case key[:3] == "GAL":
			four(p.Iono.Galileo[:], 5)
		case key == "QZSA":
			four(p.Iono.QZSS[:4], 5)
		case key == "QZSB":
			four(p.Iono.QZSS[4:], 5)
		case key == "BDSA":
			four(p.Iono.BeiDou[:4], 5)
		case key == "BDSB":
			four(p.Iono.BeiDou[4:], 5)
		case key == "IRNA":
			four(p.Iono.NavIC[:4], 5)
		case key == "IRNB":
			four(p.Iono.NavIC[4:], 5)
		}
	case is("TIME SYSTEM CORR"):
		key := string(b[:4])
		switch key {
		case "GLUT":
			p.UTC.GLONASS[0] = -column.Float(b, 5, 17)
		case "GLGP":
			p.UTC.GLONASS[1] = column.Float(b, 5, 17)
		default:
			if u := utcOf(&p.UTC, key); u != nil {
				u[0], u[1], u[2], u[3] = column.Float(b, 5, 17), column.Float(b, 22, 16), column.Float(b, 38, 7), column.Float(b, 45, 5)
				if key == "IRUT" {
					u[8] = 0
				}
			}
		}
	case is("LEAP SECONDS"):
		leapSeconds(b, p)
	}
}

// utcOf は、"GPUT" のような名前に対応する UTC の係数を返す。
func utcOf(u *navstore.UTC, key string) *[9]float64 {
	switch key {
	case "GPUT":
		return &u.GPS
	case "GAUT":
		return &u.Galileo
	case "QZUT":
		return &u.QZSS
	case "BDUT":
		return &u.BeiDou
	case "SBUT":
		return &u.SBAS
	case "IRUT":
		return &u.NavIC
	}
	return nil
}
