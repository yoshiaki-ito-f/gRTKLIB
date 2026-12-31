package rinex

import (
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden/decodedump"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// MALIB の readrnxt、sortobs、uniqnav の結果と比べる。
func TestGolden(t *testing.T) {
	start := gtime.Date(2026, 8, 5, 0, 0, 0)
	for _, c := range []struct {
		name, file string
	}{
		{"rinex2-obs-gode", "igs/gode2170.26o"},
		{"rinex3-obs-gode", "igs/GODE00USA_R_20262170000_01D_30S_MO.rnx"},
		{"rinex3-obs-tid1", "igs/TID100AUS_R_20262170000_01D_30S_MO.rnx"},
		{"rinex3-obs-mizu", "igs/MIZU00JPN_R_20262170000_01D_30S_MO.rnx"},
		{"rinex4-obs-dae2", "igs/DAE200KOR_R_20262170000_01D_30S_MO.rnx"},
		{"rinex3-nav", "igs/BRDC00IGS_R_20262170000_01D_MN.rnx"},
		{"rinex4-nav", "igs/BRD400DLR_S_20262170000_01D_MN.rnx"},
	} {
		t.Run(c.name, func(t *testing.T) {
			t.Parallel()
			f := decodedump.DataFile(t, c.file)
			var d Data
			kind, err := d.Read(f, Options{Start: start, End: start.Add(1800 - 1e-3), Receiver: gnss.Rover})
			if err != nil {
				t.Fatal(err)
			}
			var out decodedump.Dump
			if kind == Observation {
				out.Station(&d.Station)
				for _, o := range gnss.SortObservations(d.Obs) {
					out.Observation(&o)
				}
			}
			d.Nav.Sort()
			if len(d.Nav.Eph) > 0 {
				for i := range d.Nav.Eph {
					out.Ephemeris(&d.Nav.Eph[i])
				}
				for i := range d.Nav.GLO {
					out.GLOEphemeris(&d.Nav.GLO[i])
				}
				out.Params(&d.Nav.Params)
			}
			decodedump.Same(t, c.name, &out)
		})
	}
}
