package rtcm3

import (
	"fmt"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"
)

func (d *Decoder) setStation(id int) bool {
	if !d.checkStation(id) {
		return false
	}
	d.station.Name = fmt.Sprintf("%04d", id)
	return true
}

// position は、アンテナ参照点の位置(1005、1006)を読む。
func (d *Decoder) position(r *bits.Reader, height bool) decode.Event {
	if left := r.Left(); (!height && left != 140) || (height && left < 156) {
		return decode.Invalid
	}
	id, itrf := r.Int(12), r.Int(6)
	r.Skip(4)
	var pos [3]float64
	for i := range pos {
		pos[i] = r.Signed(38) * 0.0001
		if i < 2 {
			r.Skip(2)
		}
	}
	if !d.setStation(id) {
		return decode.Invalid
	}
	s := &d.station
	s.ITRFYear, s.Pos, s.Delta, s.Height = itrf, pos, [3]float64{}, 0
	if s.DeltaECEF = height; height {
		s.Height = r.Unsigned(16) * 0.0001
	}
	return decode.Station
}

// antenna は、アンテナと受信機の型(1007、1008、1033)を読む。
func (d *Decoder) antenna(r *bits.Reader, kind int) decode.Event {
	text := func() string {
		b := make([]byte, r.Int(8))
		for i := range b {
			b[i] = byte(r.U(8))
		}
		return string(b)
	}
	id := r.Int(12)
	name := text()
	setup := r.Int(8)
	var serial string
	if kind != 1007 {
		serial = text()
	}
	var receiver, version, receiverSerial string
	if kind == 1033 {
		receiver, version, receiverSerial = text(), text(), text()
	}
	if r.Left() < 0 || !d.setStation(id) {
		return decode.Invalid
	}
	s := &d.station
	s.Antenna, s.AntennaSetup, s.AntennaSerial = name, setup, serial
	if kind == 1033 {
		s.Receiver, s.ReceiverVersion, s.ReceiverSerial = receiver, version, receiverSerial
	}
	return decode.Station
}

// gloBias は、GLONASS の符号と位相のずれ(1230)を読む。
func (d *Decoder) gloBias(r *bits.Reader) decode.Event {
	if r.Left() <= 20 {
		return decode.Invalid
	}
	id, aligned := r.Int(12), r.Bool()
	r.Skip(3)
	mask := r.Int(4)
	if !d.setStation(id) {
		return decode.Invalid
	}
	d.station.GLOBias, d.station.GLOAligned = [4]float64{}, aligned
	for i := range 4 {
		if mask&(1<<(3-i)) == 0 || r.Left() < 16 {
			continue
		}
		if v := r.S(16); v != -32768 {
			d.station.GLOBias[i] = float64(v) * 0.02
		}
	}
	return decode.Station
}
