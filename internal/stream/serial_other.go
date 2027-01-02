//go:build !linux

package stream

import "errors"

var errSerial = errors.New("シリアルは Linux だけで使えます")

func validRate(int) bool                   { return true }
func openDevice(*serialPath) (conn, error) { return nil, errSerial }
func configure(conn, *serialPath) error    { return errSerial }
