package paths

import (
	"os"
	"slices"
	"strings"
	"testing"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/gtime"
)

func TestReplaceTime(t *testing.T) {
	at := gtime.Date(2026, 8, 5, 14, 47, 9)
	for in, want := range map[string]string{
		"a.obs": "a.obs", "%Y%m%d_%h%M%S": "20260805_144709", "%y%n%H": "26217o", "%W%D": "24303", "%ha%hb%hc%t": "12121245",
	} {
		if got := Replace(in, at); got != want {
			t.Errorf("%s: %s、正しくは %s", in, got, want)
		}
	}
	if got := Replace("%Y", gtime.Time{}); got != "%Y" {
		t.Error(got)
	}
	got := ReplacePeriod("%d%H.l6", at, at.Add(10*3600))
	if len(got) != 11 || got[0] != "05o.l6" || got[10] != "06a.l6" {
		t.Errorf("%v", got)
	}
	if got := ReplacePeriod("%n.nav", at, at.Add(86400)); !slices.Equal(got, []string{"217.nav", "218.nav"}) {
		t.Errorf("%v", got)
	}
}

func TestExpand(t *testing.T) {
	dir := t.TempDir() + "/"
	for _, n := range []string{"b1.obs", "A1.OBS", "a1.nav", ".a.obs"} {
		if err := os.WriteFile(dir+n, nil, 0o666); err != nil {
			t.Fatal(err)
		}
	}
	for in, want := range map[string][]string{
		"*.obs": {"A1.OBS", "b1.obs"}, "a*": {"A1.OBS", "a1.nav"}, "a*1*v": {"a1.nav"}, "no*": nil, "no.obs": {"no.obs"},
	} {
		got := Expand(dir + in)
		for i := range got {
			got[i] = strings.TrimPrefix(got[i], dir)
		}
		if !slices.Equal(got, want) {
			t.Errorf("%s: %v、正しくは %v", in, got, want)
		}
	}
	for _, c := range []struct {
		name, pattern string
		want          bool
	}{{"abc", "a*c", true}, {"ab", "ab*b", false}, {"abab", "*ab", true}, {"aa", "a*a*a", false}, {"", "*", true}} {
		if match(c.name, c.pattern) != c.want {
			t.Errorf("%q と %q", c.name, c.pattern)
		}
	}
}
