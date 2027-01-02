// Package kf は、使用中の状態だけを詰めて持つ拡張カルマンフィルタを提供する。
//
// MALIB は全衛星・全周波数ぶんの状態(4周波 PPP で 1,135 個)を固定で確保する。
// ここでは呼び出し側が MALIB と同じ「番号」(Key)で状態を指定し、State が
// 使用中のものだけを番号の昇順に詰めて持つ。並び順が MALIB の filter() が作る
// 部分行列と同じなので、計算結果はビット単位で一致する。
package kf

import (
	"slices"
)

// Key は状態の番号。測位モードごとの配置(MALIB の II()、IB() など)が決める。
// 並び順はこの番号の昇順になる。
type Key int32

// State は状態ベクトルと共分散行列。
//
// 状態は次のどれかになる。
//   - 未登録: 行列に場所が無い。X は 0、Cov は 0 を返す。
//   - 登録済み・有効: 値が 0 でなく分散が正。観測更新の対象になる。
//   - 登録済み・無効: 値が 0 か分散が 0 以下。場所はあるが観測更新されない。
//
// 値が 0 の状態を更新しないのは MALIB の filter() の規則である。
type State struct {
	keys []Key     // 登録済みの番号(昇順)
	pos  []int32   // 番号から行番号。未登録は -1
	x    []float64 // keys と同じ順
	p    []float64 // 列優先。要素 (i,j) は p[i+j*stride]
	ld   int       // stride
}

// NewState は番号 0..size-1 を扱う空の状態を作る。
func NewState(size int) *State {
	s := &State{pos: make([]int32, size)}
	for i := range s.pos {
		s.pos[i] = -1
	}
	return s
}

// Size は扱える番号の数を返す。
func (s *State) Size() int { return len(s.pos) }

// Len は登録済みの状態の数を返す。
func (s *State) Len() int { return len(s.keys) }

// Keys は登録済みの番号を昇順で返す。返り値を書き換えてはならず、
// 状態の登録や削除の後は使えない。
func (s *State) Keys() []Key { return s.keys }

// Has は k が登録済みかどうかを返す。
func (s *State) Has(k Key) bool { return s.pos[k] >= 0 }

// X は状態の値を返す。未登録なら 0。
func (s *State) X(k Key) float64 {
	if i := s.pos[k]; i >= 0 {
		return s.x[i]
	}
	return 0
}

// Cov は共分散を返す。どちらかが未登録なら 0。
func (s *State) Cov(a, b Key) float64 {
	i, j := s.pos[a], s.pos[b]
	if i < 0 || j < 0 {
		return 0
	}
	return s.p[int(i)+int(j)*s.ld]
}

// Var は分散を返す。未登録なら 0。
func (s *State) Var(k Key) float64 { return s.Cov(k, k) }

// Init は状態を値 x、分散 v で初期化し、他の状態との共分散を 0 にする。
// 未登録なら番号順の位置に登録する。x と v がともに 0 なら Drop と同じ。
func (s *State) Init(k Key, x, v float64) {
	if x == 0 && v == 0 {
		s.Drop(k)
		return
	}
	i := int(s.pos[k])
	if i < 0 {
		i = s.insert(k)
	} else {
		n := len(s.keys)
		clear(s.p[i*s.ld:][:n])
		for j := 0; j < n; j++ {
			s.p[i+j*s.ld] = 0
		}
	}
	s.x[i] = x
	s.p[i+i*s.ld] = v
}

// Set は状態の値だけを置き換える。未登録なら何もしない。
func (s *State) Set(k Key, x float64) {
	if i := s.pos[k]; i >= 0 {
		s.x[i] = x
	}
}

// AddVar は分散に q を足す(プロセスノイズ)。未登録なら何もしない。
func (s *State) AddVar(k Key, q float64) {
	if i := int(s.pos[k]); i >= 0 {
		s.p[i+i*s.ld] += q
	}
}

// AddCov は共分散に q を足す。対称な相手は変えない。どちらかが未登録なら何もしない。
func (s *State) AddCov(a, b Key, q float64) {
	if i, j := s.pos[a], s.pos[b]; i >= 0 && j >= 0 {
		s.p[int(i)+int(j)*s.ld] += q
	}
}

// Move は、位置、速度、加速度がこの順に3つずつ並ぶ k からの9つの状態を、時間 dt だけ進める。
// 使っていない状態が混じっていれば、何もせず false を返す。
func (s *State) Move(k Key, dt float64) bool {
	var r [9]int
	for i := range r {
		if r[i] = int(s.pos[k+Key(i)]); r[i] < 0 || !s.active(r[i]) {
			return false
		}
	}
	half := dt * dt / 2
	step := func(at func(row int) *float64) {
		for i := range 3 {
			p, v, a := at(r[i]), at(r[i+3]), at(r[i+6])
			*p += float64(dt**v) + float64(half**a)
			*v += float64(dt * *a)
		}
	}
	step(func(i int) *float64 { return &s.x[i] })
	for j := range s.keys {
		step(func(i int) *float64 { return &s.p[i+j*s.ld] })
	}
	for j := range s.keys {
		step(func(i int) *float64 { return &s.p[j+i*s.ld] })
	}
	return true
}

// Drop は状態を取り除く。残りの状態の値、共分散、並び順は変わらない。
func (s *State) Drop(k Key) {
	r := int(s.pos[k])
	if r < 0 {
		return
	}
	n, ld := len(s.keys), s.ld
	for j := 0; j < n; j++ {
		if j == r {
			continue
		}
		d := j
		if j > r {
			d--
		}
		src, dst := s.p[j*ld:][:n], s.p[d*ld:][:n]
		copy(dst[:r], src[:r])
		copy(dst[r:], src[r+1:])
	}
	s.keys = slices.Delete(s.keys, r, r+1)
	s.x = slices.Delete(s.x, r, r+1)
	s.pos[k] = -1
	for i := r; i < len(s.keys); i++ {
		s.pos[s.keys[i]] = int32(i)
	}
}

// Rename は、状態 from の番号を、未登録の番号 to に変える。値と共分散は変わらない。
func (s *State) Rename(from, to Key) {
	r := int(s.pos[from])
	if r < 0 || s.pos[to] >= 0 {
		return
	}
	n := len(s.keys)
	x := s.x[r]
	row, col := make([]float64, n), slices.Clone(s.p[r*s.ld:][:n])
	for j := range row {
		row[j] = s.p[r+j*s.ld]
	}
	row, col = slices.Delete(row, r, r+1), slices.Delete(col, r, r+1)
	v := s.p[r+r*s.ld]
	s.Drop(from)
	t := s.insert(to)
	s.x[t] = x
	for i, c, k := 0, 0, n; i < k; i++ {
		if i == t {
			s.p[t+t*s.ld] = v
			continue
		}
		s.p[t+i*s.ld], s.p[i+t*s.ld] = row[c], col[c]
		c++
	}
}

// insert は k を昇順の位置に登録し、行番号を返す。新しい行と列は 0 になる。
func (s *State) insert(k Key) int {
	r, _ := slices.BinarySearch(s.keys, k)
	n := len(s.keys)
	if n+1 > s.ld {
		s.reserve(n + 1)
	}
	ld := s.ld
	// 後ろの列から順に1つずつずらす。移動先が移動元を上書きしない。
	for j := n - 1; j >= 0; j-- {
		d := j
		if j >= r {
			d++
		}
		src, dst := s.p[j*ld:][:n], s.p[d*ld:][:n+1]
		copy(dst[r+1:], src[r:])
		copy(dst[:r], src[:r])
		dst[r] = 0
	}
	clear(s.p[r*ld:][:n+1])
	s.keys = slices.Insert(s.keys, r, k)
	s.x = slices.Insert(s.x, r, 0)
	for i := r; i <= n; i++ {
		s.pos[s.keys[i]] = int32(i)
	}
	return r
}

// reserve は n 個以上の状態が入るように行列を広げる。
func (s *State) reserve(n int) {
	ld := max(n+n/4, 32)
	ld = min(ld, max(n, len(s.pos)))
	p := make([]float64, ld*ld)
	m := len(s.keys)
	for j := 0; j < m; j++ {
		copy(p[j*ld:][:m], s.p[j*s.ld:][:m])
	}
	s.p, s.ld = p, ld
}

// CopyFrom は src の内容を写す。確保済みの領域を使い回す。
// 両者は同じ Size で作ったものでなければならない。
func (s *State) CopyFrom(src *State) {
	if s == src {
		return
	}
	n := len(src.keys)
	if s.ld < n {
		s.ld = src.ld
		s.p = make([]float64, s.ld*s.ld)
	}
	for _, k := range s.keys {
		s.pos[k] = -1
	}
	s.keys = append(s.keys[:0], src.keys...)
	s.x = append(s.x[:0], src.x...)
	for i, k := range s.keys {
		s.pos[k] = int32(i)
	}
	for j := 0; j < n; j++ {
		copy(s.p[j*s.ld:][:n], src.p[j*src.ld:][:n])
	}
}
