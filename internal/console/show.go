package console

import (
	"bytes"
	"fmt"
	"io"
	"maps"
	"math"
	"slices"
	"strings"
	"time"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/coord"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gnss"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/navstore"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/rtserver"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/solution"
	"github.com/yoshiaki-ito-f/gRTKLIB/internal/stream"
)

func writeOptions(w io.Writer, c *config.Config) error { return c.Write(w, "", config.Rtkrcv) }

// 表の書式は MALIB と同じ。

var statusNames = [...]string{solution.None: "-", solution.Fix: "fix", solution.Float: "float", solution.SBAS: "SBAS",
	solution.DGPS: "DGPS", solution.Single: "single", solution.PPP: "PPP", solution.DeadReckoning: "DR"}

func std(v float32) float64 { return math.Sqrt(math.Max(float64(v), 0)) }

// timeText は、設定 console-timetype の時刻を返す。
func timeText(kind int, t gtime.Time) string {
	switch kind {
	case 1:
		return gtime.GPSToUTC(t).Format(2)
	case 2:
		return gtime.GPSToUTC(t).Add(9 * 3600).Format(2)
	case 3:
		week, tow := t.GPS()
		return fmt.Sprintf("  %04d %9.2f", week, tow)
	}
	return t.Format(1)
}

func hemisphere(v float64, plus, minus string) string {
	if v < 0 {
		return minus
	}
	return plus
}

// appendSolution は、解の1行を書く。
func appendSolution(b *bytes.Buffer, c *config.Config, s *rtserver.Located) {
	if s.Status == solution.None || s.Time.IsZero() {
		return
	}
	v := &c.Server
	fmt.Fprintf(b, "%s (%-6s)", timeText(v.ConsoleTime, s.Time), strings.ToUpper(statusNames[s.Status]))
	stds := func(format string, x ...float64) {
		if v.ConsoleFlags&1 != 0 {
			fmt.Fprintf(b, format, x[0], x[1], x[2])
		}
	}
	m := s.PosCov.Matrix()
	root := func(x float64) float64 { return math.Sqrt(math.Max(x, 0)) }
	g := s.Pos.Geodetic()
	q := g.CovToENU(m)
	if v.ConsoleFormat <= 1 && c.Output.Geodetic {
		if h, ok := coord.EmbeddedGeoid.Height(g); ok {
			g.H -= h
		}
	}
	lat, lon := coord.ToDeg(g.Lat), coord.ToDeg(g.Lon)
	switch v.ConsoleFormat {
	case 0:
		for i, x := range [2]float64{lat, lon} {
			d := coord.ToDMS(math.Abs(x), 4)
			name := hemisphere(x, "N", "S")
			if i == 1 {
				name = hemisphere(x, "E", "W")
			}
			fmt.Fprintf(b, " %s:%*.0f %02.0f %07.4f", name, 2+i, d.Deg, d.Min, d.Sec)
		}
		fmt.Fprintf(b, " H:%8.3f", g.H)
		stds(" (N:%6.3f E:%6.3f U:%6.3f)", root(q[4]), root(q[0]), root(q[8]))
	case 1:
		fmt.Fprintf(b, " %s:%11.8f %s:%12.8f H:%8.3f", hemisphere(lat, "N", "S"), math.Abs(lat), hemisphere(lon, "E", "W"), math.Abs(lon), g.H)
		stds(" (E:%6.3f N:%6.3f U:%6.3fm)", root(q[0]), root(q[4]), root(q[8]))
	case 2:
		fmt.Fprintf(b, " X:%12.3f Y:%12.3f Z:%12.3f", s.Pos[0], s.Pos[1], s.Pos[2])
		stds(" (X:%6.3f Y:%6.3f Z:%6.3f)", root(m[0]), root(m[4]), root(m[8]))
	default:
		var e coord.ENU
		if s.Base.Norm() > 0 {
			p := s.Base.Geodetic()
			e, q = p.ToENU(s.Pos.Sub(s.Base)), p.CovToENU(m)
		}
		if v.ConsoleFormat == 3 {
			fmt.Fprintf(b, " E:%12.3f N:%12.3f U:%12.3f", e[0], e[1], e[2])
		} else {
			n := math.Sqrt(e[0]*e[0] + e[1]*e[1] + e[2]*e[2])
			pitch, yaw := 0.0, 0.0
			if n > 0 {
				pitch, yaw = math.Asin(e[2]/n), math.Atan2(e[0], e[1])
			}
			if yaw < 0 {
				yaw += 2 * math.Pi
			}
			fmt.Fprintf(b, " P:%12.3f Y:%12.3f L:%12.3f", coord.ToDeg(pitch), coord.ToDeg(yaw), n)
		}
		stds(" (E:%6.3f N:%6.3f U:%6.3f)", root(q[0]), root(q[4]), root(q[8]))
	}
	if v.ConsoleFlags&2 != 0 {
		fmt.Fprintf(b, " A:%4.1f R:%5.1f N:%2d", s.Age, s.Ratio, s.NumSat)
	}
	b.WriteString("\n")
}

func (s *session) solution(args []string) {
	v := parseView(args)
	srv, _, _ := s.state()
	if srv != nil && v.cycle > 0 {
		srv.TakeSolutions() // 始める前の解は表示しない
	}
	for {
		srv, _, c := s.state()
		if srv != nil {
			var b bytes.Buffer
			for _, x := range srv.TakeSolutions() {
				appendSolution(&b, &c, &x)
			}
			_, _ = s.Write(b.Bytes())
		}
		if v.cycle <= 0 {
			return
		}
		if !s.wait(v.cycle) {
			s.printf("\n")
			return
		}
	}
}

// latest は、最後の写しを返す。まだ測位していなければ、空のものを返す。
func (s *session) latest() (*rtserver.Status, *rtserver.Server, bool, config.Config) {
	srv, running, c := s.state()
	if srv == nil {
		return &rtserver.Status{Nav: navstore.NewLive()}, nil, false, c
	}
	return srv.Status(), srv, running, *srv.Config()
}

func (s *session) status(args []string) {
	s.repeat(parseView(args), func(b *bytes.Buffer) {
		st, srv, running, c := s.latest()
		appendStatus(b, s.Program, st, srv, running, &c, s.MonitorPort)
	})
}

func appendStatus(b *bytes.Buffer, program string, st *rtserver.Status, srv *rtserver.Server, running bool, c *config.Config, monitor int) {
	p := func(name, format string, a ...any) {
		fmt.Fprintf(b, "%-28s: %s\n", name, fmt.Sprintf(format, a...))
	}
	xyz := func(name string, v [3]float64) { p(name, "%.3f,%.3f,%.3f", v[0], v[1], v[2]) }
	fmt.Fprintf(b, "\n%s%-28s: %s%s\n", escBold, "Parameter", "Value", escReset)
	p("version", "%s", program)
	state, elapsed := "stop", time.Duration(0)
	if running {
		state, elapsed = "run", time.Since(srv.Began())
	}
	get := func(name string) string { v, _ := c.Get(name); return v }
	p("rtk server state", "%s", state)
	p("processing cycle (ms)", "%d", c.Server.Cycle)
	p("positioning mode", "%s", get("pos1-posmode"))
	p("frequencies", "%s", get("pos1-frequency"))
	sec := elapsed.Seconds()
	p("accumulated time to run", "%02d:%02d:%04.1f", int(sec)/3600, int(sec)/60%60, math.Mod(sec, 60))
	p("cpu time for an epoch (ms)", "%.1f", float64(st.Cost.Microseconds())/1000)
	p("# of processed epochs", "%d", st.Epochs)
	p("missing obs data count", "%d", st.Skipped)
	for i := range st.Counts {
		n := &st.Counts[i]
		p(fmt.Sprintf("# of input%d data", i+1), "obs(%d),nav(%d),gnav(%d),pos(%d),ssr(%d),err(%d)", n.Obs, n.Eph, n.GLOEph, n.Station, n.SSR, n.Errors)
	}
	for i := range st.Counts {
		var l []string
		for _, k := range slices.Sorted(maps.Keys(st.Counts[i].RTCM)) {
			l = append(l, fmt.Sprintf("%d(%d)", k, st.Counts[i].RTCM[k]))
		}
		p(fmt.Sprintf("# of rtcm%d messages", i+1), "%s", strings.Join(l, ","))
	}
	var sol solution.Solution
	var azel []coord.AzEl
	var float, fixed [3]float64
	if r := st.Result; r != nil {
		sol = r.Solution
		for _, x := range r.Sats {
			if x.Used && (c.Mode == config.Single || len(x.Signals) > 0 && x.Signals[0].Valid) {
				azel = append(azel, x.AzEl)
			}
		}
		if r.Stat != nil {
			for i, e := range r.Stat.Pos {
				if float[i] = e.X; c.Mode.Relative() {
					fixed[i] = e.Y
				}
			}
		}
	}
	p("solution status", "%s", statusNames[sol.Status])
	t := "-"
	if !sol.Time.IsZero() {
		t = sol.Time.Format(9)
	}
	p("time of receiver clock rover", "%s", t)
	p("time sys offset (ns)", "%.3f,%.3f,%.3f,%.3f", sol.ClockBias[1]*1e9, sol.ClockBias[2]*1e9, sol.ClockBias[3]*1e9, sol.ClockBias[4]*1e9)
	p("solution interval (s)", "%.3f", st.Interval)
	p("age of differential (s)", "%.3f", sol.Age)
	p("ratio for ar validation", "%.3f", sol.Ratio)
	p("# of satellites rover", "%d", len(st.Obs[0]))
	p("# of satellites base", "%d", len(st.Obs[1]))
	p("# of valid satellites", "%d", sol.NumSat)
	d := coord.ComputeDOP(azel, 0)
	p("GDOP/PDOP/HDOP/VDOP", "%.1f,%.1f,%.1f,%.1f", d.G, d.P, d.H, d.V)
	llh := func(name string, r coord.ECEF) (g coord.Geodetic) {
		if r.Norm() > 0 {
			g = r.Geodetic()
		}
		p(name, "%.8f,%.8f,%.3f", coord.ToDeg(g.Lat), coord.ToDeg(g.Lon), g.H)
		return g
	}
	xyz("pos xyz (m) rover", sol.Pos)
	g := llh("pos llh (deg,m) rover", sol.Pos)
	xyz("pos xyz std (m) rover", [3]float64{std(sol.PosCov[0]), std(sol.PosCov[1]), std(sol.PosCov[2])})
	xyz("vel enu (m/s) rover", g.ToENU(sol.Vel))
	xyz("pos xyz float (m) rover", float)
	xyz("pos xyz fixed (m) rover", fixed)
	xyz("pos xyz (m) base", st.Base)
	llh("pos llh (deg,m) base", st.Base)
	p("# of average single pos base", "%d", st.BaseCount)
	for i, n := range [2]string{"rover", "base"} {
		a := &c.Antenna[i]
		p("ant type "+n, "%s", strings.TrimSpace(a.Type))
		p("ant delta "+n, "%.3f %.3f %.3f", a.Delta[0], a.Delta[1], a.Delta[2])
	}
	length := func(r [3]float64) float64 {
		if !c.Mode.Relative() || coord.ECEF(r).Norm() <= 0 {
			return 0
		}
		return coord.ECEF(r).Sub(st.Base).Norm()
	}
	p("baseline length float (m)", "%.3f", length(float))
	p("baseline length fixed (m)", "%.3f", length(fixed))
	p("monitor port", "%d", monitor)
}

// frequencyNames は、衛星の表での周波数の名前。
var frequencyNames = [...]int{1, 2, 5, 7, 8, 6}

func okText(b bool) string {
	if b {
		return "OK"
	}
	return "-"
}

func (s *session) satellite(args []string) {
	v := parseView(args)
	s.repeat(v, func(b *bytes.Buffer) {
		st, _, _, _ := s.latest()
		appendSatellites(b, st, v)
	})
}

func appendSatellites(b *bytes.Buffer, st *rtserver.Status, v view) {
	nf := v.nfreq
	if nf <= 0 || nf > len(frequencyNames) {
		nf = len(frequencyNames)
	}
	fmt.Fprintf(b, "\n%s%3s %2s %5s %4s", escBold, "SAT", "C1", "Az", "El")
	for _, f := range [...]string{" L%d", "  Fix%d", "  P%dRes", "   L%dRes", "  Sl%d", "  Lock%d", " Rj%d"} {
		for j := range nf {
			fmt.Fprintf(b, f, frequencyNames[j])
		}
	}
	b.WriteString(escReset + "\n")
	if st.Result == nil {
		return
	}
	for i := range st.Result.Sats {
		x := &st.Result.Sats[i]
		if x.AzEl.El <= 0 || !v.systems.Has(x.Sat.System()) {
			continue
		}
		az := coord.ToDeg(x.AzEl.Az)
		if az < 0 {
			az += 360
		}
		fmt.Fprintf(b, "%3s %2s %5.1f %4.1f", x.Sat, okText(x.Used), az, coord.ToDeg(x.AzEl.El))
		column := func(f func(*solution.SignalStatus)) {
			for j := range nf {
				var g solution.SignalStatus
				if j < len(x.Signals) {
					g = x.Signals[j]
				}
				f(&g)
			}
		}
		column(func(g *solution.SignalStatus) { fmt.Fprintf(b, " %2s", okText(g.Valid)) })
		column(func(g *solution.SignalStatus) {
			fmt.Fprintf(b, " %5s", [...]string{"-", "FLOAT", "FIX", "HOLD"}[g.Fix&3])
		})
		column(func(g *solution.SignalStatus) { fmt.Fprintf(b, "%7.3f", g.CodeRes) })
		column(func(g *solution.SignalStatus) { fmt.Fprintf(b, "%8.4f", g.PhaseRes) })
		column(func(g *solution.SignalStatus) { fmt.Fprintf(b, " %4d", g.NumSlip) })
		column(func(g *solution.SignalStatus) { fmt.Fprintf(b, " %6d", g.Lock) })
		column(func(g *solution.SignalStatus) { fmt.Fprintf(b, " %3d", g.NumRej) })
		b.WriteString("\n")
	}
}

func (s *session) observ(args []string) {
	v := parseView(args)
	s.repeat(v, func(b *bytes.Buffer) {
		st, _, _, _ := s.latest()
		appendObservations(b, st, v)
	})
}

func appendObservations(b *bytes.Buffer, st *rtserver.Status, v view) {
	nf := v.nfreq
	if nf <= 0 || nf > gnss.NumFreq {
		nf = gnss.NumFreq
	}
	fmt.Fprintf(b, "\n%s%-22s %3s %s", escBold, "      TIME(GPST)", "SAT", "R")
	for _, f := range [...]string{" C%d", " S%d", "        P%d(m)", "       L%d(cyc)", "  D%d(Hz)"} {
		for j := range nf {
			fmt.Fprintf(b, f, j+1)
		}
	}
	fmt.Fprintf(b, " LLI%s\n", escReset)
	for _, list := range st.Obs {
		for i := range list {
			o := &list[i]
			if !v.systems.Has(o.Sat.System()) {
				continue
			}
			fmt.Fprintf(b, "%s %3s %d", o.Time.Format(2), o.Sat, o.Rcv)
			g := o.Signal[:nf]
			for j := range g {
				fmt.Fprintf(b, "%3s", g[j].Code)
			}
			for j := range g {
				fmt.Fprintf(b, "%3.0f", g[j].SNRdB())
			}
			for j := range g {
				fmt.Fprintf(b, "%13.3f", g[j].Range)
			}
			for j := range g {
				fmt.Fprintf(b, "%14.3f", g[j].Phase)
			}
			for j := range g {
				fmt.Fprintf(b, "%8.1f", g[j].Doppler)
			}
			b.WriteString(" ")
			for j := range g {
				fmt.Fprintf(b, "%1X", uint8(g[j].LLI))
			}
			b.WriteString("\n")
		}
	}
}

func timeOr(t gtime.Time) string {
	if t.IsZero() {
		return "-"
	}
	return t.Format(0)
}

func (s *session) navidata(args []string) {
	v := parseView(args)
	s.repeat(v, func(b *bytes.Buffer) {
		st, _, _, _ := s.latest()
		appendNavigation(b, st, v)
	})
}

// now は、暦と補正の有効期間を判定する時刻を返す。
func now(st *rtserver.Status) gtime.Time {
	if st.Result != nil {
		return st.Result.Solution.Time
	}
	return st.Time
}

func appendNavigation(b *bytes.Buffer, st *rtserver.Status, v view) {
	fmt.Fprintf(b, "\n%s%3s %3s %3s %3s %3s %3s %3s %19s %19s %19s %3s %3s%s\n", escBold, "SAT", "S", "IOD", "IOC", "FRQ", "A/A", "SVH",
		"Toe", "Toc", "Ttr/Tof", "L2C", "L2P", escReset)
	t, n := now(st), st.Nav.Current(true)
	for i := range n.Eph {
		if e := &n.Eph[i]; v.systems.Has(e.Sat.System()) {
			fmt.Fprintf(b, "%3s %3s %3d %3d %3d %3d %03X %19s %19s %19s %3d %3d\n", e.Sat, okText(e.Valid(t)), e.IODE, e.IODC, 0, e.SVA, e.SVH,
				timeOr(e.Toe), timeOr(e.Toc), timeOr(e.Ttr), e.Code, e.Flag)
		}
	}
	for i := range n.GLO {
		if e := &n.GLO[i]; v.systems.Has(e.Sat.System()) {
			fmt.Fprintf(b, "%3s %3s %3d %3d %3d %3d  %02X %19s %19s %19s %3d %3d\n", e.Sat, okText(e.Valid(t)), e.IODE, 0, e.FCN, e.Age, e.SVH,
				timeOr(e.Toe), "-", timeOr(e.Tof), 0, 0)
		}
	}
	b.WriteString("ION:")
	for _, x := range n.Params.Iono.GPS {
		fmt.Fprintf(b, " %9.2E", x)
	}
	b.WriteString("\nUTC:")
	u := &n.Params.UTC.GPS
	for _, x := range u[:4] {
		fmt.Fprintf(b, " %9.2E", x)
	}
	fmt.Fprintf(b, "  LEAPS: %.0f\n", u[4])
}

func (s *session) ssr(args []string) {
	v := parseView(args)
	s.repeat(v, func(b *bytes.Buffer) {
		st, _, _, _ := s.latest()
		appendSSR(b, st, v)
	})
}

func appendSSR(b *bytes.Buffer, st *rtserver.Status, v view) {
	fmt.Fprintf(b, "\n%s%3s %3s %3s %3s %3s %19s %6s %6s %6s %6s %6s %6s %8s %6s %6s %6s%s\n", escBold, "SAT", "S", "UDI", "IOD", "URA", "T0",
		"D0-A", "D0-C", "D0-R", "D1-A", "D1-C", "D1-R", "C0", "C1", "C2", "C-HR", escReset)
	t := now(st)
	for i := 1; i <= gnss.MaxSat; i++ {
		sat := gnss.Sat(i)
		c := st.Nav.SSR(navstore.Main, sat)
		if c == nil || c.Time[0].IsZero() || !v.systems.Has(sat.System()) {
			continue
		}
		fmt.Fprintf(b, "%3s %3s %3.0f %3d %3d %19s %6.3f %6.3f %6.3f %6.3f %6.3f %6.3f %8.3f %6.3f %6.4f %6.3f\n",
			sat, okText(math.Abs(t.Sub(c.Time[0])) <= 1800), c.Interval[0], c.IODE, c.URA, c.Time[0].Format(0),
			c.Orbit[0], c.Orbit[1], c.Orbit[2], c.OrbitRate[0]*1e3, c.OrbitRate[1]*1e3, c.OrbitRate[2]*1e3,
			c.Clock[0], c.Clock[1]*1e3, c.Clock[2]*1e3, c.HighRateClock)
	}
}

var streamNames = map[config.StreamType]string{config.StreamOff: "-", config.StreamSerial: "serial", config.StreamFile: "file",
	config.StreamTCPSvr: "tcpsvr", config.StreamTCPCli: "tcpcli", config.StreamNTRIPSvr: "ntripsvr",
	config.StreamNTRIPCli: "ntripcli", config.StreamNTRIPCas: "ntripcas"}

func (s *session) stream(args []string) {
	s.repeat(parseView(args), func(b *bytes.Buffer) {
		_, srv, running, c := s.latest()
		if !running {
			_, _, c = s.state()
		}
		list := rtserver.Streams(&c, srv)
		m := rtserver.StreamInfo{Name: "monitor", Output: config.FormatLLH}
		if o := s.Options.Monitor; o != nil {
			m.Type, m.Path, m.Status = config.StreamTCPSvr, fmt.Sprintf(":%d", s.MonitorPort), o.Status()
		}
		appendStreams(b, append(list, m))
	})
}

func appendStreams(b *bytes.Buffer, list []rtserver.StreamInfo) {
	inputs := map[config.InputFormat]string{config.InputRTCM3: "rtcm3", config.InputBINEX: "binex", config.InputSP3: "sp3", config.InputStat: "stat", config.InputL6: "l6"}
	outputs := [...]string{"llh", "xyz", "enu", "nmea", "stat"}
	fmt.Fprintf(b, "\n%s%-12s %-8s %-5s %s %10s %7s %10s %7s %-24s %s%s\n", escBold, "Stream", "Type", "Fmt", "S", "In-byte", "In-bps",
		"Out-byte", "Out-bps", "Path", "Message", escReset)
	for i := range list {
		x := &list[i]
		format := "-"
		switch {
		case strings.HasPrefix(x.Name, "input"):
			if f, ok := inputs[x.Input]; ok {
				format = f
			}
		case !strings.HasPrefix(x.Name, "log") && int(x.Output) < len(outputs):
			format = outputs[x.Output]
		}
		state := "-"
		if x.State == stream.Failed {
			state = "E"
		} else if x.State != stream.Closed {
			state = "C"
		}
		fmt.Fprintf(b, "%-12s %-8s %-5s %s %10d %7d %10d %7d %-24.24s %s\n", x.Name, streamNames[x.Type], format, state,
			x.In, x.InBPS, x.Out, x.OutBPS, hidePassword(x.Path), x.Message)
	}
}

// hidePassword は、NTRIP のパスのうち、パスワードを隠す。
func hidePassword(path string) string {
	at := strings.LastIndexByte(path, '@')
	if at < 0 {
		return path
	}
	user, _, ok := strings.Cut(path[:at], ":")
	if !ok {
		return path
	}
	return user + ":***" + path[at:]
}
