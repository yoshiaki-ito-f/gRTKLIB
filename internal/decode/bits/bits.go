// Package bits は、ビット単位で詰めた値を読む。
package bits

// Reader は、先頭から順に値を読む。範囲の外は 0 として読む。
type Reader struct {
	Buf []byte
	Pos int // 次に読むビットの位置
}

// Left は、まだ読んでいないビット数を返す。
func (r *Reader) Left() int { return len(r.Buf)*8 - r.Pos }

// Skip は n ビット飛ばす。
func (r *Reader) Skip(n int) { r.Pos += n }

// Peek は、いまの位置から at ビット先にある n ビットを、位置を変えずに読む。
func (r *Reader) Peek(at, n int) uint64 {
	t := Reader{r.Buf, r.Pos + at}
	return t.U(n)
}

// U は n ビット(64 以下)の符号なし整数を読む。
func (r *Reader) U(n int) uint64 {
	var v uint64
	for n > 0 {
		i, off := r.Pos>>3, r.Pos&7
		k := min(8-off, n)
		var b byte
		if i >= 0 && i < len(r.Buf) {
			b = r.Buf[i]
		}
		v = v<<k | uint64(b>>(8-off-k))&(1<<k-1)
		r.Pos += k
		n -= k
	}
	return v
}

// Int は n ビットの符号なし整数を int で返す。
func (r *Reader) Int(n int) int { return int(r.U(n)) }

// Bool は1ビットを読む。
func (r *Reader) Bool() bool { return r.U(1) != 0 }

// S は n ビットの2の補数の整数を読む。
func (r *Reader) S(n int) int64 { return int64(r.U(n)<<(64-n)) >> (64 - n) }

// Signed は n ビットの2の補数の整数を実数で返す。
func (r *Reader) Signed(n int) float64 { return float64(r.S(n)) }

// Unsigned は n ビットの符号なし整数を実数で返す。
func (r *Reader) Unsigned(n int) float64 { return float64(r.U(n)) }

// SignMag は、先頭が符号、残りが絶対値の n ビットの整数を読む。
func (r *Reader) SignMag(n int) float64 {
	neg := r.Bool()
	v := float64(r.U(n - 1))
	if neg {
		return -v
	}
	return v
}

var crc24q = func() (t [256]uint32) {
	for i := range t {
		c := uint32(i) << 16
		for range 8 {
			c <<= 1
			if c&0x1000000 != 0 {
				c ^= 0x1864CFB
			}
		}
		t[i] = c
	}
	return t
}()

// CRC24Q は、RTCM3 と SBAS で使う24ビットの検査符号を求める。
func CRC24Q(b []byte) uint32 {
	var c uint32
	for _, x := range b {
		c = c<<8&0xFFFFFF ^ crc24q[byte(c>>16)^x]
	}
	return c
}

// CRC16 は、BINEX で使う16ビットの検査符号(CCITT)を求める。
func CRC16(b []byte) uint16 {
	var c uint16
	for _, x := range b {
		c ^= uint16(x) << 8
		for range 8 {
			if c&0x8000 != 0 {
				c = c<<1 ^ 0x1021
			} else {
				c <<= 1
			}
		}
	}
	return c
}
