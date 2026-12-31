package gtime

// leap はうるう秒の表の1行。start(UTC)以後、UTC-GPST が offset 秒になる。
type leap struct {
	start  Time
	offset float64
}

// leaps は新しい順に並ぶ。新しいうるう秒が決まったら先頭に足す。
var leaps = [...]leap{
	{Date(2017, 1, 1, 0, 0, 0), -18},
	{Date(2015, 7, 1, 0, 0, 0), -17},
	{Date(2012, 7, 1, 0, 0, 0), -16},
	{Date(2009, 1, 1, 0, 0, 0), -15},
	{Date(2006, 1, 1, 0, 0, 0), -14},
	{Date(1999, 1, 1, 0, 0, 0), -13},
	{Date(1997, 7, 1, 0, 0, 0), -12},
	{Date(1996, 1, 1, 0, 0, 0), -11},
	{Date(1994, 7, 1, 0, 0, 0), -10},
	{Date(1993, 7, 1, 0, 0, 0), -9},
	{Date(1992, 7, 1, 0, 0, 0), -8},
	{Date(1991, 1, 1, 0, 0, 0), -7},
	{Date(1990, 1, 1, 0, 0, 0), -6},
	{Date(1988, 1, 1, 0, 0, 0), -5},
	{Date(1985, 7, 1, 0, 0, 0), -4},
	{Date(1983, 7, 1, 0, 0, 0), -3},
	{Date(1982, 7, 1, 0, 0, 0), -2},
	{Date(1981, 7, 1, 0, 0, 0), -1},
}

// GPSToUTC は GPST を UTC に直す。
func GPSToUTC(t Time) Time {
	for _, l := range leaps {
		if u := t.Add(l.offset); u.Sub(l.start) >= 0 {
			return u
		}
	}
	return t
}

// UTCToGPS は UTC を GPST に直す。
func UTCToGPS(t Time) Time {
	for _, l := range leaps {
		if t.Sub(l.start) >= 0 {
			return t.Add(-l.offset)
		}
	}
	return t
}
