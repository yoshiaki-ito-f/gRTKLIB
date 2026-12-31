// Command rnx2rtkp は、RINEX などのファイルから測位解を求める。引数は MALIB の
// rnx2rtkp と同じ。
package main

import (
	"errors"
	"fmt"
	"io"
	"os"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/postproc"
)

const version = "rnx2rtkp(gRTKLIB ver.0.1.0)"

const usage = `使い方: rnx2rtkp [オプション]... ファイル [...]

最初の観測ファイルをローバー、2番目を基準局の観測とします。ほかに、RINEX の放送暦、
精密時計、SP3、L6(MADOCA-PPP)、RTCM3 のファイルを指定できます。-k の設定より、ほかの
オプションを優先します。ファイル名には * と、%Y などの日付の記号を使えます。

 -?              この説明を表示
 -k file         設定ファイル
 -o file         解のファイル [標準出力]
 -ts ds ts       処理の開始日時 (ds=y/m/d ts=h:m:s) [観測の先頭]
 -te de te       処理の終了日時 (de=y/m/d te=h:m:s) [観測の末尾]
 -ti tint        処理の間隔(秒) [すべて]
 -p mode         測位モード (0:single,1:dgps,2:kinematic,3:static,4:moving-base,
                 5:fixed,6:ppp-kinematic,7:ppp-static) [2]
 -m mask         仰角マスク(度) [15]
 -sys s[,s...]   衛星系 (G:GPS,R:GLONASS,E:Galileo,J:QZSS,C:BeiDou,I:NavIC) [G,R]
 -f freq         相対測位で使う周波数の数 [2]
 -v thres        アンビギュイティ決定の比検定のしきい値 [3.0]
 -b              後ろ向きの処理
 -c              前向きと後ろ向きの結合
 -i              エポックごとのアンビギュイティ決定
 -h              アンビギュイティの固定と保持
 -e              解を ECEF の x/y/z で出力
 -a              解を基線の東/北/上で出力
 -n              解を NMEA-0183 で出力
 -g              緯度と経度を度分秒で出力
 -t              時刻を yyyy/mm/dd hh:mm:ss.ss で出力 [GPS週と秒]
 -u              時刻を UTC で出力 [GPST]
 -d col          時刻の小数点以下の桁数 [3]
 -s sep          区切り文字 [空白]
 -r x y z        基準局の ECEF 座標(m)。fixed ではローバーの座標
 -l lat lon hgt  基準局の緯度と経度(度)、高さ(m)。fixed ではローバーの座標
 -ign_chierr     カイ二乗検定の結果を無視
 -sta staname    観測点の名前 [RINEX の観測点名]
 -subssr file    代替の補正のファイル
 -opkf level     PPP の状態を file-pppkf に出力 (0:なし,1:値,2:値と分散,
                 3:さらに最後の共分散行列) [0]
 -y level        統計の出力 (0:なし,1:状態,2:残差) [0]
 -ver            版を表示
`

// errUsage は、引数が正しくないことを示す。
var errUsage = errors.New("引数が正しくありません。-? で使い方を表示します")

func main() { os.Exit(run(os.Args[1:], os.Stdout, os.Stderr)) }

func run(args []string, stdout, stderr io.Writer) int {
	job := &postproc.Job{Program: version, Stdout: stdout, Stderr: stderr}
	done, err := parse(job, args)
	if err == nil && !done {
		err = job.Run()
	}
	if err != nil {
		for _, s := range strings.Split(err.Error(), "\n") {
			fmt.Fprintln(stderr, "error: "+s)
		}
		return 1
	}
	return 0
}

// parse は引数を読む。説明か版を表示して終わるときは done が true になる。
func parse(job *postproc.Job, args []string) (done bool, err error) {
	c := config.DefaultNoFile()
	for i := 0; i+1 < len(args); i++ { // 設定ファイルは、位置によらず最初に読む
		if args[i] != "-k" {
			continue
		}
		i++
		var warns []config.Warning
		if c, warns, err = config.Load(args[i], config.Rnx2rtkp); err != nil {
			return false, err
		}
		for _, w := range warns {
			fmt.Fprintln(job.Stderr, "warning:", w)
		}
	}
	job.Config = c

	p := parser{args: args}
	for len(p.args) > 0 && p.err == nil {
		name := p.args[0]
		p.args = p.args[1:]
		if p.name = name; !strings.HasPrefix(name, "-") {
			job.Inputs = append(job.Inputs, name)
			continue
		}
		switch name {
		case "-k":
			p.text()
		case "-o":
			job.Output = p.text()
		case "-ts":
			job.Start = p.time()
		case "-te":
			job.End = p.time()
		case "-ti":
			c.Interval = p.float()
		case "-p":
			c.Mode = config.PosMode(p.int(0, 7))
		case "-m":
			c.ElMask = p.float() * coord.Deg
		case "-sys":
			c.Systems = p.systems()
		case "-f":
			c.NumFreq = p.int(1, 5)
		case "-v":
			c.AR.Ratio = p.float()
		case "-b":
			c.Direction = config.Backward
		case "-c":
			c.Direction = config.Combined
		case "-i":
			c.AR.Mode = config.ARInstantaneous
		case "-h":
			c.AR.Mode = config.ARFixHold
		case "-e":
			c.Output.Format = config.FormatXYZ
		case "-a":
			c.Output.Format = config.FormatENU
		case "-n":
			c.Output.Format = config.FormatNMEA
		case "-g":
			c.Output.DMS = true
		case "-t":
			c.Output.Calendar = true
		case "-u":
			c.Output.TimeSys = config.UTC
		case "-d":
			c.Output.TimeDigits = p.int(0, 12)
		case "-s":
			c.Output.Sep = p.text()
		case "-r", "-l":
			t := config.PosXYZ
			if name == "-l" {
				t = config.PosLLH
			}
			pos := [3]float64{p.float(), p.float(), p.float()}
			for i := range c.Antenna {
				c.Antenna[i].PosType, c.Antenna[i].Pos = t, pos
			}
		case "-ign_chierr":
			c.NoChiTest = true
		case "-sta":
			job.Station = p.text()
		case "-subssr":
			job.SubstituteSSR = p.text()
		case "-y":
			c.Output.Stat = config.StatLevel(p.int(0, 2))
		case "-x":
			if p.int(0, 5) > 0 {
				fmt.Fprintln(job.Stderr, "warning: -x のデバッグ出力はありません。無視します")
			}
		case "-opkf":
			job.FilterLevel = p.int(0, 3)
		case "-sbfatt", "-sbfimu", "-ubxins":
			return false, fmt.Errorf("%s(慣性航法の統合)にはまだ対応していません", name)
		case "-ver":
			fmt.Fprintln(job.Stderr, version)
			return true, nil
		case "-?":
			fmt.Fprint(job.Stderr, usage)
			return true, nil
		default:
			return false, fmt.Errorf("%s: %w", name, errUsage)
		}
	}
	return false, p.err
}

// parser は、オプションの値を順に取り出す。最初の誤りを err に残す。
type parser struct {
	args []string
	name string // 読んでいるオプション
	err  error
}

func (p *parser) fail(value string) {
	if p.err == nil {
		p.err = fmt.Errorf("%s の値 %q を読めません", p.name, value)
	}
}

func (p *parser) text() string {
	if len(p.args) == 0 {
		if p.err == nil {
			p.err = fmt.Errorf("%s の値がありません", p.name)
		}
		return ""
	}
	s := p.args[0]
	p.args = p.args[1:]
	return s
}

func (p *parser) float() float64 {
	s := p.text()
	v, err := strconv.ParseFloat(s, 64)
	if err != nil {
		p.fail(s)
	}
	return v
}

func (p *parser) int(low, high int) int {
	s := p.text()
	v, err := strconv.Atoi(s)
	if err != nil || v < low || v > high {
		p.fail(s)
		return low
	}
	return v
}

func (p *parser) time() gtime.Time {
	s := p.text() + " " + p.text()
	t, err := gtime.ParseCalendar(strings.NewReplacer("/", " ", ":", " ").Replace(s))
	if err != nil {
		p.fail(s)
	}
	return t
}

func (p *parser) systems() (list gnss.System) {
	s := p.text()
	names := map[string]gnss.System{"G": gnss.GPS, "R": gnss.GLONASS, "E": gnss.Galileo, "J": gnss.QZSS, "C": gnss.BeiDou, "I": gnss.NavIC}
	for _, n := range strings.Split(s, ",") {
		sys, ok := names[n]
		if !ok {
			p.fail(s)
		}
		list |= sys
	}
	return list
}
