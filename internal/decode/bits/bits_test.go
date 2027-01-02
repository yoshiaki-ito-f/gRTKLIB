package bits

import (
	"encoding/hex"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/golden"
)

func TestGolden(t *testing.T) {
	type in struct {
		Hex      string
		Pos, Len int
	}
	type out struct {
		GetBitU, GetBitS int64
		CRC24Q           uint32
	}
	golden.Each(t, "bits", func(t *testing.T, in in, out out) {
		b, err := hex.DecodeString(in.Hex)
		if err != nil {
			t.Fatal(err)
		}
		u, s := Reader{b, in.Pos}, Reader{b, in.Pos}
		if g := int64(u.U(in.Len)); g != out.GetBitU {
			t.Errorf("U = %d、正解は %d", g, out.GetBitU)
		}
		if g := s.S(in.Len); g != out.GetBitS {
			t.Errorf("S = %d、正解は %d", g, out.GetBitS)
		}
		if g := CRC24Q(b); g != out.CRC24Q {
			t.Errorf("CRC = %d、正解は %d", g, out.CRC24Q)
		}
	})
}

func TestReader(t *testing.T) {
	r := Reader{Buf: []byte{0b1010_0110, 0xFF}}
	if a, b, c := r.U(3), r.SignMag(3), r.S(4); a != 5 || b != 1 || c != -5 {
		t.Errorf("%d %v %d", a, b, c)
	}
	if v := r.Peek(0, 6); v != 63 || r.Left() != 6 {
		t.Errorf("%d、残り %d", v, r.Left())
	}
	if v := r.U(10); v != 63<<4 { // 範囲の外は 0
		t.Errorf("%d", v)
	}
	if g := CRC24Q([]byte("123456789")); g != 0xCDE703 {
		t.Errorf("CRC %#x", g)
	}
	if g := CRC16([]byte("123456789")); g != 0x31C3 {
		t.Errorf("CRC16 %#x", g)
	}
}

func TestWriter(t *testing.T) {
	w := new(Writer).Put(3, 5, 7, -3, 4, 0x1F, 70, -1) // 入りきらない桁は捨て、64ビットを超えても符号を広げる
	w.PutSignMag(5, -6).PutSignMag(5, 6)
	r := Reader{Buf: w.Buf}
	if a, b, c, d, e := r.U(3), r.S(7), r.U(4), r.S(35), r.S(35); a != 5 || b != -3 || c != 15 || d != -1 || e != -1 {
		t.Errorf("%d %d %d %d %d", a, b, c, d, e)
	}
	if a, b := r.SignMag(5), r.SignMag(5); a != -6 || b != 6 {
		t.Errorf("%v %v", a, b)
	}
	if b := w.RTCM3(); b[0] != 0xD3 || int(b[2]) != len(w.Buf) || len(b) != len(w.Buf)+6 || CRC24Q(b) != 0 {
		t.Errorf("%x", b)
	}
}
