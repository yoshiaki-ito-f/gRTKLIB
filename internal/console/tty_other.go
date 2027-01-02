//go:build !linux

package console

import "os"

type tty struct{ *os.File }

func openTTY(path string) (*tty, error) {
	f, err := os.OpenFile(path, os.O_RDWR, 0)
	return &tty{f}, err
}
