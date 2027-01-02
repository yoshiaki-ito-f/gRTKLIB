package binex

import (
	"bufio"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden/decodedump"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// MALIB の input_bnxf の結果と、届いた順に比べる。
func TestGolden(t *testing.T) {
	f := bufio.NewReader(decodedump.DataFile(t, "malib/TKSC_20260805000000.bnx"))
	start := gtime.Date(2026, 8, 5, 0, 0, 0)
	d := New(decode.Options{Time: start})
	var out decodedump.Dump
	for {
		b, err := f.ReadByte()
		if err != nil {
			break
		}
		ev := d.Byte(b)
		if ev == decode.None {
			continue
		}
		if d.Time().Sub(start) >= 300 {
			break
		}
		switch ev {
		case decode.Observation:
			for _, o := range gnss.SortObservations(d.Observations()) {
				out.Observation(&o)
			}
		case decode.Ephemeris:
			if e, g := d.Ephemeris(); e != nil {
				out.Ephemeris(e)
			} else if g != nil {
				out.GLOEphemeris(g)
			}
		case decode.Station:
			out.Station(d.Station())
		default:
			out.Return(int(ev))
		}
	}
	decodedump.Same(t, "binex-tksc", &out)
}
