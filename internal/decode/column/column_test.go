package column

import (
	"math"
	"strconv"
	"strings"
	"testing"
)

func TestParseFloat(t *testing.T) {
	for s, want := range map[string]float64{
		" 12.5  ": 12.5, "-0.5D-03": -0.5e-3, "1.2x": 1.2, "": 0, "   ": 0, "abc": 0, ".5": 0.5, "3.": 3,
		"1e400": math.Inf(1), "1E": 1, "0.123456789012345678901E+05": 0.123456789012345678901e5,
	} {
		if got, _ := ParseFloat([]byte(s)); got != want {
			t.Errorf("%q = %v、期待は %v", s, got, want)
		}
	}
	for _, s := range []string{"-0.195312500000D-02", "0.515371528816E+04", "9007199254740993", "123456789.123", "4.9406564584124654e-324"} {
		want, _ := strconv.ParseFloat(strings.Replace(s, "D", "E", 1), 64)
		if got, _ := ParseFloat([]byte(s)); got != want {
			t.Errorf("%q = %v、期待は %v", s, got, want)
		}
	}
}
