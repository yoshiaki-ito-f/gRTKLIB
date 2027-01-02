package main

import (
	"errors"
	"fmt"
	"strconv"
	"strings"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/convert"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
)

const maxOutputs = 4

// format は、データの形式。出力に指定すれば、変換する。
type format string

// formats は、RTKLIB で使える形式の名前。
var formats = map[format]bool{"rtcm2": true, "rtcm3": true, "nov": true, "ubx": true, "swift": true, "hemis": true, "stq": true, "javad": true,
	"nvs": true, "binex": true, "rt17": true, "sbf": true, "unicore": true}

// endpoint は、引数で指定された1つの入出力。
type endpoint struct {
	kind    config.StreamType
	path    string
	format  format // 空なら指定なし
	log     string
	command string // 受信機への命令のファイル
	message string // 変換して送るメッセージ。-out より前の -msg の値
}

// flags は、起動の引数。
type flags struct {
	in      endpoint
	out     []endpoint
	convert conversion

	timeout, reconnect, nmea, swap, display, relayBack int
	position                                           coord.ECEF
	setPosition                                        bool
	proxy                                              string
	trace                                              int
	traceFile                                          string
	daemon, virtual, version, help                     bool
	warnings                                           []string
}

// conversion は、形式の変換の引数。
type conversion struct {
	station  int // 0 なら、入力の番号を使う
	options  string
	antenna  [3]string // 型、シリアル番号、設置番号
	receiver [3]string // 型、版、シリアル番号
}

// schemes は、パスの先頭の種類の名前。
var schemes = map[string]config.StreamType{"serial": config.StreamSerial, "file": config.StreamFile, "tcpsvr": config.StreamTCPSvr,
	"tcpcli": config.StreamTCPCli, "ntrip": config.StreamNTRIPCli, "ntrips": config.StreamNTRIPSvr, "ntripc": config.StreamNTRIPCas,
	"udpsvr": config.StreamUDPSvr, "udpcli": config.StreamUDPCli}

// parseStream は、種類://パス#形式 を分ける。種類が無ければファイルとみなす。
func parseStream(s string) (e endpoint, err error) {
	e.kind, e.path = config.StreamFile, s
	scheme, rest, ok := strings.Cut(s, "://")
	if ok {
		if e.kind, ok = schemes[scheme]; !ok {
			return e, fmt.Errorf("unknown stream type: %s://", scheme)
		}
		e.path = rest
	}
	i := strings.LastIndexByte(e.path, '#')
	if i < 0 {
		return e, nil
	}
	f := e.path[i+1:]
	if _, err := strconv.Atoi(f); err == nil && e.kind == config.StreamSerial {
		return e, nil // 受信したデータを配る TCP のポート
	}
	if !formats[format(f)] {
		return e, fmt.Errorf("unknown format: #%s", f)
	}
	e.path, e.format = e.path[:i], format(f)
	return e, nil
}

// setup は、アンテナの設置番号を読む。空なら 0。
func setup(s string) (int, error) {
	if s == "" {
		return 0, nil
	}
	n, err := strconv.Atoi(strings.TrimSpace(s))
	if err != nil || n < 0 || n > 255 {
		return 0, fmt.Errorf("invalid antenna setup: %s", s)
	}
	return n, nil
}

func parse(args []string) (f flags, err error) {
	f.timeout, f.reconnect, f.swap, f.display = 10000, 10000, 30, 5000
	f.in.kind = config.StreamFile
	commands := [maxOutputs + 1]string{}
	log, message := "", convert.DefaultMessages
	takeLog := func() string { l := log; log = ""; return l }
	dropLog := func() {
		if log != "" {
			f.warnings = append(f.warnings, "log is ignored because no -in or -out follows it: "+log)
		}
	}
	hasIn := false
	for i := 0; i < len(args); i++ {
		name := args[i]
		// next は、引数の値を n 個返す。
		next := func(n int) []string {
			if err != nil {
				return make([]string, n)
			}
			if i+n >= len(args) {
				err = fmt.Errorf("%s needs %d value(s)", name, n)
				return make([]string, n)
			}
			v := args[i+1 : i+1+n]
			i += n
			return v
		}
		text := func() string { return next(1)[0] }
		integer := func(low int) int {
			s := text()
			v, e := strconv.Atoi(s)
			if err == nil && (e != nil || v < low) {
				err = fmt.Errorf("%s: invalid value: %s", name, s)
			}
			return v
		}
		numbers := func() (v [3]float64) {
			for k, s := range next(3) {
				var e error
				if v[k], e = strconv.ParseFloat(s, 64); err == nil && (e != nil || !(v[k] > -1e9 && v[k] < 1e9)) {
					err = fmt.Errorf("%s: invalid value: %s", name, s)
				}
			}
			return v
		}
		// names は、コンマで区切った、3個までの文字列を返す。
		names := func() (v [3]string) {
			s := text()
			list := strings.Split(s, ",")
			if err == nil && len(list) > len(v) {
				err = fmt.Errorf("%s: up to %d items: %s", name, len(v), s)
			}
			copy(v[:], list)
			return v
		}
		switch name {
		case "-in", "-out":
			s := text()
			if err != nil {
				break
			}
			var e endpoint
			if e, err = parseStream(s); err != nil {
				err = fmt.Errorf("%s: %w", name, err)
				break
			}
			e.log = takeLog()
			if name == "-out" {
				if len(f.out) == maxOutputs {
					err = fmt.Errorf("too many -out: up to %d", maxOutputs)
				}
				e.message = message
				f.out = append(f.out, e)
			} else if hasIn {
				err = errors.New("-in can be given only once")
			} else {
				f.in, hasIn = e, true
			}
		case "-log":
			dropLog()
			log = text()
		case "-c":
			commands[0] = text()
		case "-c1", "-c2", "-c3", "-c4":
			commands[name[2]-'0'] = text()
		case "-p":
			v := numbers()
			if err == nil && (v[0] < -90 || v[0] > 90 || v[1] < -360 || v[1] > 360) {
				err = errors.New("-p: latitude or longitude is out of range")
			}
			f.position = coord.Geodetic{Lat: v[0] * coord.Deg, Lon: v[1] * coord.Deg, H: v[2]}.ECEF()
			f.setPosition = true
		case "-px":
			f.position, f.setPosition = coord.ECEF(numbers()), true
		case "-msg":
			message = text()
		case "-sta":
			f.convert.station = integer(0)
			if err == nil && f.convert.station > 4095 {
				err = errors.New("-sta: up to 4095")
			}
		case "-opt":
			f.convert.options = text()
		case "-a":
			f.convert.antenna = names()
			if _, e := setup(f.convert.antenna[2]); err == nil && e != nil {
				err = fmt.Errorf("-a: %w", e)
			}
		case "-i":
			f.convert.receiver = names()
		case "-o":
			numbers()
			f.warnings = append(f.warnings, "-o is not used")
		case "-s":
			f.timeout = integer(0)
		case "-r":
			f.reconnect = integer(0)
		case "-n":
			f.nmea = integer(0)
		case "-f":
			f.swap = integer(0)
		case "-d":
			f.display = integer(1)
		case "-b":
			f.relayBack = integer(0)
		case "-x":
			f.proxy = text()
		case "-l":
			text()
			f.warnings = append(f.warnings, "-l is not used")
		case "-t":
			f.trace = integer(0)
		case "-fl":
			f.traceFile = text()
		case "-virtual":
			f.virtual = true
		case "--daemon", "--deamon": // 後のものは、RTKLIB で使えるつづり
			f.daemon = true
		case "--version":
			f.version = true
		case "-h", "-help", "--help":
			f.help = true
		default:
			err = fmt.Errorf("invalid argument (-h for help): %s", name)
		}
		if err != nil {
			return f, err
		}
	}
	if len(f.out) == 0 {
		f.out = []endpoint{{kind: config.StreamFile, log: takeLog(), message: message}}
	}
	dropLog()
	f.in.command = commands[0]
	for i, c := range commands[1:] {
		if i < len(f.out) {
			f.out[i].command = c
		} else if c != "" {
			return f, fmt.Errorf("-c%d: there is no output %d", i+1, i+1)
		}
	}
	return f, nil
}
