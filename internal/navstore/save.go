package navstore

import (
	"bufio"
	"fmt"
	"io"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// saved は、航法データの保存ファイルの1行にある値の読み先か、書く値。並びは MALIB と同じ。
func (e *Ephemeris) saved() (ints []*int, times []*gtime.Time, reals []*float64, tail []*int) {
	return []*int{&e.IODE, &e.IODC, &e.SVA, &e.SVH}, []*gtime.Time{&e.Toe, &e.Toc, &e.Ttr},
		[]*float64{&e.A, &e.E, &e.I0, &e.OMG0, &e.Omega, &e.M0, &e.DeltaN, &e.OMGDot, &e.IDot, &e.Crc, &e.Crs, &e.Cuc,
			&e.Cus, &e.Cic, &e.Cis, &e.Toes, &e.Fit, &e.F0, &e.F1, &e.F2, &e.TGD[0]}, []*int{&e.Code, &e.Flag}
}

func (e *GLOEphemeris) saved() (ints []*int, times []*gtime.Time, reals []*float64, tail []*int) {
	p, v, a := &e.Pos, &e.Vel, &e.Acc
	return []*int{&e.IODE, &e.FCN, &e.SVH, &e.SVA, &e.Age}, []*gtime.Time{&e.Toe, &e.Tof},
		[]*float64{&p[0], &p[1], &p[2], &v[0], &v[1], &v[2], &a[0], &a[1], &a[2], &e.TauN, &e.GammaN, &e.DTauN}, nil
}

// Save は、次の運転の始めに使うため、いまの放送暦と GPS の電離層と UTC の係数を書く。
func (l *Live) Save(w io.Writer) error {
	b := l.Current(false)
	out := bufio.NewWriter(w)
	line := func(s gnss.Sat, ints []*int, times []*gtime.Time, reals []*float64, tail []*int) {
		out.WriteString(s.String())
		for _, p := range ints {
			fmt.Fprintf(out, ",%d", *p)
		}
		for _, p := range times {
			fmt.Fprintf(out, ",%d", p.Sec)
		}
		for _, p := range reals {
			fmt.Fprintf(out, ",%.14E", *p)
		}
		for _, p := range tail {
			fmt.Fprintf(out, ",%d", *p)
		}
		out.WriteByte('\n')
	}
	for i := range b.Eph {
		i1, t, r, i2 := b.Eph[i].saved()
		line(b.Eph[i].Sat, i1, t, r, i2)
	}
	for i := range b.GLO {
		i1, t, r, i2 := b.GLO[i].saved()
		line(b.GLO[i].Sat, i1, t, r, i2)
	}
	out.WriteString("IONUTC")
	for _, v := range b.Params.Iono.GPS {
		fmt.Fprintf(out, ",%.14E", v)
	}
	for _, v := range b.Params.UTC.GPS[:4] {
		fmt.Fprintf(out, ",%.14E", v)
	}
	fmt.Fprintf(out, ",%.0f", b.Params.UTC.GPS[4])
	return out.Flush()
}

// Load は、Save か MALIB の rtkrcv が書いた航法データを読む。読めない行は飛ばす。
func (l *Live) Load(r io.Reader) error {
	sc := bufio.NewScanner(r)
	for sc.Scan() {
		f := strings.Split(strings.TrimSpace(sc.Text()), ",")
		if f[0] == "IONUTC" {
			if v, ok := parseReals(f[1:]); ok && len(v) >= 13 {
				copy(l.params.Iono.GPS[:], v[:8])
				copy(l.params.UTC.GPS[:], v[8:13])
			}
			continue
		}
		s, err := gnss.ParseSat(f[0])
		if err != nil {
			continue
		}
		if s.System() == gnss.GLONASS {
			if e := (&GLOEphemeris{Sat: s}); parseSaved(f[1:], e.saved) {
				l.PutGLOEphemeris(e)
			}
		} else if e := (&Ephemeris{Sat: s}); parseSaved(f[1:], e.saved) {
			l.PutEphemeris(e)
		}
	}
	return sc.Err()
}

func parseReals(f []string) ([]float64, bool) {
	v := make([]float64, len(f))
	for i := range f {
		var err error
		if v[i], err = strconv.ParseFloat(strings.TrimSpace(f[i]), 64); err != nil || v[i]-v[i] != 0 {
			return nil, false
		}
	}
	return v, true
}

func parseSaved(f []string, fields func() ([]*int, []*gtime.Time, []*float64, []*int)) bool {
	ints, times, reals, tail := fields()
	v, ok := parseReals(f)
	if !ok || len(v) < len(ints)+len(times)+len(reals)+len(tail) {
		return false
	}
	next := func() float64 { x := v[0]; v = v[1:]; return x }
	for _, p := range ints {
		*p = int(next())
	}
	for _, p := range times {
		p.Sec = int64(next())
	}
	for _, p := range reals {
		*p = next()
	}
	for _, p := range tail {
		*p = int(next())
	}
	return times[0].Sec > 0
}
