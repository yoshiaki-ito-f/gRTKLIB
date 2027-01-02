package console

import (
	"os"
	"syscall"
	"unsafe"
)

// tty は、1文字ずつ読むようにした端末。Close で元に戻す。
type tty struct {
	*os.File
	old syscall.Termios
	raw bool
}

// openTTY は、端末 path を開く。
func openTTY(path string) (*tty, error) {
	f, err := os.OpenFile(path, os.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK, 0)
	if err != nil {
		return nil, err
	}
	t := &tty{File: f}
	if t.raw = t.ioctl(syscall.TCGETS, &t.old); t.raw {
		n := t.old
		n.Iflag, n.Oflag, n.Lflag = 0, 0, 0
		n.Cc[syscall.VMIN], n.Cc[syscall.VTIME] = 1, 0
		t.ioctl(syscall.TCSETS, &n)
	}
	return t, nil
}

func (t *tty) ioctl(req uintptr, v *syscall.Termios) bool {
	c, err := t.SyscallConn()
	if err != nil {
		return false
	}
	var errno syscall.Errno
	err = c.Control(func(fd uintptr) {
		_, _, errno = syscall.Syscall(syscall.SYS_IOCTL, fd, req, uintptr(unsafe.Pointer(v)))
	})
	return err == nil && errno == 0
}

func (t *tty) Close() error {
	if t.raw {
		t.ioctl(syscall.TCSETS, &t.old)
	}
	return t.File.Close()
}
