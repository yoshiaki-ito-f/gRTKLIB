// Package bitstest は、解読器の試験で使う小さなメッセージを作る。
package bitstest

import "github.com/yoshiaki-ito-f/gRTKLIB/internal/decode/bits"

// Writer は、値を先頭から順にビット単位で詰める。
type Writer struct {
	Buf []byte
	Pos int
}

// Put は、n ビットの値を続けて書く。負の値は2の補数にする。並びは n, 値, n, 値, …
func (w *Writer) Put(nv ...int) *Writer {
	for i := 0; i+1 < len(nv); i += 2 {
		for k := nv[i] - 1; k >= 0; k-- {
			if w.Pos&7 == 0 {
				w.Buf = append(w.Buf, 0)
			}
			w.Buf[w.Pos>>3] |= byte(nv[i+1]>>min(k, 63)&1) << (7 - w.Pos&7)
			w.Pos++
		}
	}
	return w
}

// RTCM3 は、本文に見出しと検査符号を付けて1つの RTCM3 メッセージにする。
func (w *Writer) RTCM3() []byte {
	n := len(w.Buf)
	b := append([]byte{0xD3, byte(n >> 8), byte(n)}, w.Buf...)
	c := bits.CRC24Q(b)
	return append(b, byte(c>>16), byte(c>>8), byte(c))
}
