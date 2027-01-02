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

const usage = `usage: rnx2rtkp [option]... file [...]

The first observation file is the rover and the second is the base station. RINEX
broadcast ephemeris, precise clock, SP3, L6 (MADOCA-PPP) and RTCM3 files can also be
given. Other options take precedence over the file given with -k. File names may
contain * and date keywords such as %Y.

 -?              print this help
 -k file         configuration file
 -o file         solution file [stdout]
 -ts ds ts       start date and time (ds=y/m/d ts=h:m:s) [start of observations]
 -te de te       end date and time (de=y/m/d te=h:m:s) [end of observations]
 -ti tint        processing interval (s) [all]
 -p mode         positioning mode (0:single,1:dgps,2:kinematic,3:static,4:moving-base,
                 5:fixed,6:ppp-kinematic,7:ppp-static) [2]
 -m mask         elevation mask (deg) [15]
 -sys s[,s...]   satellite systems (G:GPS,R:GLONASS,E:Galileo,J:QZSS,C:BeiDou,I:NavIC) [G,R]
 -f freq         number of frequencies for relative positioning [2]
 -v thres        ratio test threshold for ambiguity resolution [3.0]
 -b              backward processing
 -c              combined forward and backward processing
 -i              instantaneous ambiguity resolution
 -h              fix and hold ambiguities
 -e              output solutions in ECEF x/y/z
 -a              output solutions in baseline east/north/up
 -n              output solutions in NMEA-0183
 -g              output latitude and longitude in degrees, minutes and seconds
 -t              output time as yyyy/mm/dd hh:mm:ss.ss [GPS week and seconds]
 -u              output time in UTC [GPST]
 -d col          number of decimals of time [3]
 -s sep          field separator [space]
 -r x y z        base station ECEF coordinates (m), or the rover's for fixed
 -l lat lon hgt  base station latitude, longitude (deg) and height (m), or the rover's for fixed
 -ign_chierr     ignore the result of the chi-square test
 -sta staname    station name [name in RINEX]
 -subssr file    substitute correction file
 -opkf level     output PPP states to file-pppkf (0:off,1:values,2:values and variances,
                 3:also the final covariance matrix) [0]
 -y level        output statistics (0:off,1:states,2:residuals) [0]
 -ver            print version
`

// errUsage は、引数が正しくないことを示す。
var errUsage = errors.New("invalid argument (-? for help)")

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
				fmt.Fprintln(job.Stderr, "warning: -x (debug trace) is not available and is ignored")
			}
		case "-opkf":
			job.FilterLevel = p.int(0, 3)
		case "-sbfatt", "-sbfimu", "-ubxins":
			return false, fmt.Errorf("%s (INS integration) is not supported yet", name)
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
		p.err = fmt.Errorf("%s: invalid value %q", p.name, value)
	}
}

func (p *parser) text() string {
	if len(p.args) == 0 {
		if p.err == nil {
			p.err = fmt.Errorf("%s: missing value", p.name)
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
