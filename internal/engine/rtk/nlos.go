package rtk

import (
	"math"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/mat"
)

// 反射波の多い場所のための処理(pos2-nlos)で使う値。
const (
	codeStd   = 0.9 // 天頂近くの衛星の、擬似距離の両局の差の標準偏差(m)
	nlosSigma = 3.0 // 矛盾とみなす残差の、標準偏差に対する比

	nlosMemory = 10.0 // 衛星ごとの判定をならす時定数(s)
	nlosScore  = 0.3  // ならした判定がこれを超える間は、矛盾の無いエポックでも使わない

	minPrior = 0.5 // スタティックで、これまでの位置を拘束に使うときの標準偏差の下限(m)

	goodSNRCode  = 48.0 // これより弱い信号の重みを下げる(dBHz)。擬似距離
	goodSNRPhase = 42.0 // 位相

	maxFixStd = 0.07 // 固定解とみなす位置の標準偏差の上限(m)
)

// snrFactor は、信号の強さ snr(dBHz)による、観測誤差の分散の倍率を返す。強さが分からなければ 1。
func snrFactor(snr float64, code bool) float64 {
	good := goodSNRPhase
	if code {
		good = goodSNRCode
	}
	if snr <= 0 || snr >= good {
		return 1
	}
	return math.Pow(10, (good-snr)/10)
}

// codeDifference は、1つの信号の、擬似距離の両局の差。
type codeDifference struct {
	pair   int        // 衛星の番号
	clock  int        // 受信機時計の差の番号。衛星系と周波数ごとに別にする
	v, std float64    // 残差と標準偏差(m)
	los    coord.ECEF // 衛星の方向
	weight float64    // 0(使わない)から 1
}

// findReflected は、擬似距離の両局の差が、ほかの衛星と矛盾する衛星に、使わない印を付ける。
//
// 反射波だけを受けた衛星の擬似距離は、数 m から数十 m 長くなる。そのような衛星がいくつあっても、
// 残りの衛星どうしは1つの位置で説明できるので、打ち切り最小二乗で、その組を探す。
func (s *Solver) findReflected() {
	for i := range s.pairs {
		s.pairs[i].track.reflected = false
	}
	list, clocks := s.codeDifferences()
	residual, ok := s.fitCodes(list, 3+clocks)
	if !ok {
		return
	}
	for i := range list {
		if math.Abs(residual(&list[i])) > nlosSigma {
			s.pairs[list[i].pair].track.reflected = true
		}
	}
	// 反射波はしばらく続くので、少し前の判定も引き継ぐ。受信の途切れた間は、判定を変えない。
	gain := math.Min(1, math.Abs(s.tt)/nlosMemory)
	for i := range s.pairs {
		t, v := s.pairs[i].track, 0.0
		if t.reflected {
			v = 1
		}
		t.score += float64(gain * (v - t.score))
		t.reflected = t.reflected || t.score > nlosScore
	}
}

// codeDifferences は、使える擬似距離の両局の差と、受信機時計の差の数を返す。
func (s *Solver) codeDifferences() (list []codeDifference, clocks int) {
	index := map[[2]int]int{}
	for i := range s.pairs {
		p := &s.pairs[i]
		std := codeStd / math.Sqrt(math.Sin(p.rover.azel.El)+0.1)
		if p.sat.System() == gnss.GLONASS {
			std *= glonassFact
		}
		if s.cfg.Iono == config.IonoFree {
			std *= freeFact
		}
		for f := range s.nsig {
			j := f + s.nsig
			if !s.valid(p, j) {
				continue
			}
			key := [2]int{p.group, f}
			if _, ok := index[key]; !ok {
				index[key] = len(index)
			}
			list = append(list, codeDifference{pair: i, clock: index[key], v: p.rover.res[j] - p.base.res[j],
				std: std, los: p.rover.los, weight: 1})
		}
	}
	return list, len(index)
}

// fitCodes は、位置のずれと時計の差の n 個の値を、矛盾する観測を除きながら求め、観測の残差
// (標準偏差との比)を返す関数を返す。除く観測は、初めは重みをなだらかに変えておき、少しずつ
// 0 か 1 に近づけて決める(graduated non-convexity)。観測が足りなければ ok は false。
func (s *Solver) fitCodes(list []codeDifference, n int) (residual func(*codeDifference) float64, ok bool) {
	if len(list) < n+2 {
		return nil, false
	}
	prior := 0.0
	if s.cfg.Mode == config.Static {
		x := s.state
		if v := (x.Var(keyPos) + x.Var(keyPos+1) + x.Var(keyPos+2)) / 3; v < 1 {
			prior = math.Max(3*math.Sqrt(v), minPrior)
		}
	}
	rows := len(list) + n
	h, v := make([]float64, rows*n), make([]float64, rows)
	dx, q := make([]float64, n), make([]float64, n*n)
	solve := func() bool {
		clear(h)
		for i := range list {
			o := &list[i]
			w, row := math.Sqrt(o.weight)/o.std, h[i*n:]
			for k, e := range o.los {
				row[k] = -e * w
			}
			row[3+o.clock] = w
			v[i] = o.v * w
		}
		for i := range n { // 位置の拘束。ほかは、解けなくならないための弱い拘束
			w := 1e-4
			if i < 3 && prior > 0 {
				w = 1 / prior
			}
			h[(len(list)+i)*n+i] = w
		}
		return mat.LeastSquares(h, v, n, rows, dx, q) == nil
	}
	residual = func(o *codeDifference) float64 {
		return (o.v + mat.Dot(o.los[:], dx[:3]) - dx[3+o.clock]) / o.std
	}
	if !solve() {
		return nil, false
	}
	worst := 0.0
	for i := range list {
		worst = math.Max(worst, square(residual(&list[i])))
	}
	const limit = nlosSigma * nlosSigma
	if worst <= limit {
		return residual, true
	}
	for mu := limit / (2*worst - limit); mu < 1e3; mu *= 1.5 {
		for i := range list {
			o := &list[i]
			switch r := square(residual(o)); {
			case r <= mu/(mu+1)*limit:
				o.weight = 1
			case r >= (mu+1)/mu*limit:
				o.weight = 0
			default:
				o.weight = math.Sqrt(limit*mu*(mu+1)/r) - mu
			}
		}
		if !solve() {
			return nil, false
		}
	}
	return residual, true
}

// trust は、部分アンビギュイティ決定で衛星を外す順を決める値を返す。小さいものから外す。
func (s *Solver) trust(p *pair) float64 {
	if !s.cfg.NLOS {
		return p.track.azel.El
	}
	// 弱い信号と、始まったばかりの弧を先に外す。
	lock := max(p.track.signal[0].Lock, 0)
	return -s.variance(p, 0, false, 0) * (1 + 20/float64(lock+1))
}

// uncertain は、固定解の位置が、衛星の配置のために、固定解とみなせないほど不確かかどうかを返す。
func (s *Solver) uncertain() bool {
	x := s.fixed
	return s.cfg.NLOS && x.Var(keyPos)+x.Var(keyPos+1)+x.Var(keyPos+2) > maxFixStd*maxFixStd
}
