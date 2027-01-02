package postproc

import (
	"bufio"
	"errors"
	"fmt"
	"io"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/auxdata"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/engine/spp"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
)

// errNoPosition は、設定の方法では位置が得られないことを示す。
type errNoPosition string

func (e errNoPosition) Error() string { return string(e) }

// locateStations は、相対測位の基準局と、fixed の移動局の位置を求める。設定の方法で位置が得られ
// なければ、警告して、単独測位の平均を使う。
func (j *Job) locateStations(r *auxdata.Report, d *data) {
	mode := j.Config.Mode
	set := func(site int, what string, dst *coord.ECEF) {
		p, err := j.locate(d, site)
		var missing errNoPosition
		if errors.As(err, &missing) {
			if p, err = j.average(d, gnss.Rover+gnss.Receiver(site)); err == nil {
				g := p.Geodetic()
				r.Warnf("no position for the %s, so the average of single positioning is used (latitude %.9f deg, longitude %.9f deg, height %.4f m): %v\n"+
					"         its error (possibly several meters) goes directly into the solutions",
					what, coord.ToDeg(g.Lat), coord.ToDeg(g.Lon), g.H, missing)
			} else {
				err = fmt.Errorf("%v; single positioning as a substitute also failed", missing)
			}
		}
		if err != nil {
			r.Errorf("position of the %s is unknown: %v", what, err)
		}
		*dst = p
	}
	if mode == config.FixedPos {
		set(0, "rover", &d.Ref.RoverPos)
	}
	if mode.Relative() && mode != config.MovingBase {
		set(1, "base station", &d.Ref.Base.Pos)
	}
}

// locate は、局 site(0:ローバー、1:基準局)のアンテナの位置を、設定の ant1-postype か ant2-postype に従って求める。
func (j *Job) locate(d *data, site int) (r coord.ECEF, err error) {
	a, sta := &j.Config.Antenna[site], &d.station[site]
	switch a.PosType {
	case config.PosLLH, config.PosXYZ:
		if r, _ = a.Fixed(); r.Norm() < 1e6 {
			return r, errNoPosition(fmt.Sprintf("no coordinates in ant%d-pos1 to ant%d-pos3", site+1, site+1))
		}
		return r, nil
	case config.PosSingle:
		return j.average(d, gnss.Rover+gnss.Receiver(site))
	case config.PosFile:
		path := j.Config.Files.StaPos
		if path == "" {
			return r, errNoPosition("no station position file in file-staposfile")
		}
		found := false
		if err := auxdata.Parse(path, func(f io.Reader) (err error) {
			r, found, err = readStation(f, sta.Name)
			return err
		}); err != nil {
			return r, fmt.Errorf("cannot read station position file: %s: %w", path, err)
		}
		if !found {
			return r, errNoPosition(fmt.Sprintf("%q is not in the station position file: %s", sta.Name, path))
		}
		return r, nil
	case config.PosRINEX:
		if sta.Pos.Norm() <= 0 {
			return r, errNoPosition("no position in the observation file header")
		}
		delta := coord.ECEF(sta.Delta)
		if !sta.DeltaECEF {
			delta = sta.Pos.Geodetic().ToECEF(coord.ENU{sta.Delta[0], sta.Delta[1], sta.Delta[2] + sta.Height})
		}
		for i := range r {
			r[i] = sta.Pos[i] + delta[i]
		}
		return r, nil
	}
	return r, errNoPosition(fmt.Sprintf("ant%d-postype rtcm and raw cannot be used in post-processing", site+1))
}

// average は、受信機 rcv の単独測位の平均を返す。1秒より細かい観測は、整数秒だけを使う。
func (j *Job) average(d *data, rcv gnss.Receiver) (r coord.ECEF, err error) {
	s := spp.New(j.Config, d.Ref.Tables.Tables)
	var sol solution.Solution
	n := 0
	for _, e := range j.epochs(d.obs, rcv) {
		if len(e.obs) == 0 || !gtime.InSpan(e.time, gtime.Time{}, gtime.Time{}, 1) {
			continue
		}
		if _, err := s.Solve(e.obs, d.nav, &sol); err != nil {
			continue
		}
		for i := range r {
			r[i] += sol.Pos[i]
		}
		n++
	}
	if n == 0 {
		return r, errors.New("single positioning failed")
	}
	for i := range r {
		r[i] /= float64(n)
	}
	return r, nil
}

// readStation は、観測点の位置のファイル(緯度、経度、高さ、名前。% から後は注釈)から、name の位置を読む。
// 大文字と小文字は区別しない。ファイルの名前は、name の初めの部分でもよい。
func readStation(f io.Reader, name string) (r coord.ECEF, ok bool, err error) {
	sc := bufio.NewScanner(f)
	for sc.Scan() {
		line, _, _ := strings.Cut(sc.Text(), "%")
		w := strings.Fields(line)
		if len(w) < 4 || len(w[3]) > len(name) || !strings.EqualFold(w[3], name[:len(w[3])]) {
			continue
		}
		var v [3]float64
		for i := range v {
			if v[i], err = strconv.ParseFloat(w[i], 64); err != nil {
				return r, false, err
			}
		}
		return coord.Geodetic{Lat: v[0] * coord.Deg, Lon: v[1] * coord.Deg, H: v[2]}.ECEF(), true, nil
	}
	return r, false, sc.Err()
}
