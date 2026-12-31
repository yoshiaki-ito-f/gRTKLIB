package rtcm3

import (
	"bufio"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden/decodedump"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// fixedClock は、いつも同じ時刻(UTC)を返す時計。
type fixedClock gtime.Time

func (c fixedClock) Now() gtime.Time { return gtime.Time(c) }

// MALIB の input_rtcm3f の結果と、届いた順に比べる。
func TestGolden(t *testing.T) {
	const name = "rtcm3-tid1"
	f := bufio.NewReader(decodedump.DataFile(t, "rtcm3/TID100AUS_20262170000_01H_30S.rtcm3"))
	start := gtime.Date(2026, 8, 5, 0, 0, 0)
	d := New(decode.Options{Time: start, Clock: fixedClock(gtime.GPSToUTC(start))})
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
		if d.Time().Sub(start) >= 3600 {
			break
		}
		switch ev {
		case decode.Observation:
			for i := range d.Observations() {
				out.Observation(&d.Observations()[i])
			}
		case decode.Ephemeris:
			if e, g := d.Ephemeris(); e != nil {
				out.Ephemeris(e)
			} else {
				out.GLOEphemeris(g)
			}
		case decode.Station:
			out.Station(d.Station())
		case decode.Correction:
			for s, c := range d.SSR().Updated() {
				out.SSR(s, c)
				d.SSR().Clear(s)
			}
		default:
			out.Return(int(ev))
		}
	}
	decodedump.Same(t, name, &out)
}
