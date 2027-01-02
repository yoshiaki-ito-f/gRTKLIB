package auxdata

import (
	"strings"
	"testing"
)

func TestDateOfName(t *testing.T) {
	for in, want := range map[string]string{
		"PRN204L6QZS_20260805000000.l6": "2026/08/05", "2026217L.209.l6": "2026/08/05", "STR1_20262170000_01H.rtcm3": "2026/08/05",
		"a.l6": "", "x2026999.l6": "",
	} {
		d, ok := DateOfName(in)
		if ok != (want != "") || ok && !strings.HasPrefix(d.Format(0), want) {
			t.Errorf("%s: %v %v", in, d.Format(0), ok)
		}
	}
}
