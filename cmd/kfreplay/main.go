// Command kfreplay は、MALIB の PPP が行った状態操作とフィルタ計算の記録を
// 再生し、結果の一致と所要時間を確かめる。記録の作り方は
// tools/kfproto/README.md を参照。
package main

import (
	"encoding/binary"
	"fmt"
	"math"
	"os"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/kf"
)

type op struct {
	kind, a, b int32
	v, w       float64
	obs        *kf.Obs
	x          []kf.Coef // エポック末の正解
	hash       uint64
}

func load(path string) (ops []op, nx int) {
	b, err := os.ReadFile(path)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	i := 0
	i32 := func() int32 { v := int32(binary.LittleEndian.Uint32(b[i:])); i += 4; return v }
	f64 := func() float64 { v := math.Float64frombits(binary.LittleEndian.Uint64(b[i:])); i += 8; return v }
	for i < len(b) {
		o := op{kind: i32()}
		switch o.kind {
		case 1:
			o.a, o.b, o.v, o.w = i32(), i32(), f64(), f64()
		case 2, 3:
			o.a, o.b, o.v = i32(), i32(), f64()
		case 4:
			o.a, o.b = i32(), i32()
		case 5:
			o.a = i32()
			m := int(i32())
			rows := make([][]kf.Coef, m)
			for j := range rows {
				rows[j] = make([]kf.Coef, i32())
				for c := range rows[j] {
					rows[j][c] = kf.Coef{Key: kf.Key(i32()), H: f64()}
				}
			}
			v, r := make([]float64, m), make([]float64, m)
			for j := range v {
				v[j] = f64()
			}
			for j := range r {
				r[j] = f64()
			}
			o.obs = new(kf.Obs)
			for j := range v {
				o.obs.Add(v[j], r[j], rows[j]...)
			}
		case 6:
			nx = int(i32())
			o.x = make([]kf.Coef, i32())
			for c := range o.x {
				o.x[c] = kf.Coef{Key: kf.Key(i32()), H: f64()}
			}
			o.hash = binary.LittleEndian.Uint64(b[i:])
			i += 8
		default:
			fmt.Fprintf(os.Stderr, "%s: unknown operation %d (offset %d)\n", path, o.kind, i)
			os.Exit(1)
		}
		ops = append(ops, o)
	}
	return ops, nx
}

func main() {
	if len(os.Args) != 2 {
		fmt.Fprintln(os.Stderr, "usage: kfreplay file")
		os.Exit(2)
	}
	ops, nx := load(os.Args[1])
	var st [8]*kf.State
	for i := range st {
		st[i] = kf.NewState(nx)
	}
	var f kf.Filter
	var tState, tCopy, tFilter time.Duration
	epochs, filters, bad, maxN, maxM := 0, 0, 0, 0, 0
	sumN, sumM := 0, 0
	t0 := time.Now()
	phase := time.Now()
	lap := func(d *time.Duration) { now := time.Now(); *d += now.Sub(phase); phase = now }
	var tCheck time.Duration
	for _, o := range ops {
		switch o.kind {
		case 1:
			st[o.a].Init(kf.Key(o.b), o.v, o.w)
		case 2:
			st[o.a].AddVar(kf.Key(o.b), o.v)
		case 3:
			st[o.a].Set(kf.Key(o.b), o.v)
		case 4:
			lap(&tState)
			st[o.a].CopyFrom(st[o.b])
			lap(&tCopy)
		case 5:
			lap(&tState)
			filters++
			maxN, maxM = max(maxN, st[o.a].Len()), max(maxM, o.obs.Len())
			sumN += st[o.a].Len()
			sumM += o.obs.Len()
			if err := f.Update(st[o.a], o.obs); err != nil {
				fmt.Println("filter:", err)
			}
			lap(&tFilter)
		case 6:
			lap(&tState)
			ok := st[0].Hash() == o.hash
			for _, c := range o.x {
				ok = ok && st[0].X(c.Key) == c.H
			}
			if !ok {
				bad++
			}
			epochs++
			lap(&tCheck)
		}
	}
	total := time.Since(t0) - tCheck
	ms := func(d time.Duration) float64 { return d.Seconds() * 1e3 / float64(epochs) }
	fmt.Printf("Go: epochs=%d filters=%d n(avg/max)=%d/%d m(avg/max)=%d/%d mismatches=%d\n",
		epochs, filters, sumN/filters, maxN, sumM/filters, maxM, bad)
	fmt.Printf("Go: ms/epoch total=%.3f state=%.3f copy=%.3f filter=%.3f\n", ms(total), ms(tState), ms(tCopy), ms(tFilter))
	if bad > 0 {
		os.Exit(1)
	}
}
