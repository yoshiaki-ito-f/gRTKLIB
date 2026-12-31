package qzsl6

import (
	"bufio"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden/decodedump"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

// MALIB の input_qzssl6f の結果と、届いた順に比べる。
func TestGolden(t *testing.T) {
	for _, c := range []struct {
		name, file string
		start      gtime.Time
	}{
		{"l6e-prn204-2026", "malib/PRN204L6QZS_20260805000000.l6", gtime.Date(2026, 8, 5, 0, 0, 0)},
		{"l6d-prn201-2026", "malib/PRN201L6QZS_20260805000000.l6", gtime.Date(2026, 8, 5, 0, 0, 0)},
		{"l6e-prn209-2024", "malib/2024235L.209.l6", gtime.Date(2024, 8, 22, 11, 0, 0)},
	} {
		t.Run(c.name, func(t *testing.T) {
			t.Parallel()
			f := bufio.NewReader(decodedump.DataFile(t, c.file))
			d := New(decode.Options{Time: c.start})
			end := c.start.Add(600)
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
				if d.Time().Sub(end) >= 0 {
					break
				}
				if ev == decode.Invalid {
					out.Return(-1)
					continue
				}
				if r := d.TakeRegion(); r != nil {
					out.Region(r)
				}
				for s, c := range d.SSR().Updated() {
					out.SSR(s, c)
					d.SSR().Clear(s)
				}
			}
			decodedump.Same(t, c.name, &out)
		})
	}
}
