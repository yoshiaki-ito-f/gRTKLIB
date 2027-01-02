package stream

import (
	"fmt"
	"os"
	"syscall"
	"unsafe"
)

// rates は、シリアルの速さ(bps)に対応する設定値。
var rates = map[int]uint32{
	300: syscall.B300, 600: syscall.B600, 1200: syscall.B1200, 2400: syscall.B2400, 4800: syscall.B4800, 9600: syscall.B9600,
	19200: syscall.B19200, 38400: syscall.B38400, 57600: syscall.B57600, 115200: syscall.B115200, 230400: syscall.B230400,
	460800: syscall.B460800, 921600: syscall.B921600,
}

const (
	rateMask = 0x100F     // CBAUD
	rtsCts   = 0x80000000 // CRTSCTS
)

func validRate(rate int) bool { return rates[rate] != 0 }

func openDevice(p *serialPath) (conn, error) {
	// 待たずに開くと、os.File の読み書きは、データが来るまで待つ間も Close で終わらせられる。
	f, err := os.OpenFile(p.device, os.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK, 0)
	if err != nil {
		return nil, fmt.Errorf("cannot open serial port: %w", err)
	}
	if err := configure(f, p); err != nil {
		f.Close()
		return nil, err
	}
	return f, nil
}

// configure は、加工なしで1バイトから読めるようにし、速さなどを決める。
func configure(c conn, p *serialPath) error {
	f, ok := c.(*os.File)
	if !ok {
		return fmt.Errorf("not a serial port: %s", p.device)
	}
	raw, err := f.SyscallConn()
	if err != nil {
		return err
	}
	var t syscall.Termios
	var errno syscall.Errno
	if err := raw.Control(func(fd uintptr) {
		if _, _, errno = syscall.Syscall(syscall.SYS_IOCTL, fd, syscall.TCGETS, uintptr(unsafe.Pointer(&t))); errno != 0 {
			return
		}
		t.Iflag, t.Oflag, t.Lflag = 0, 0, 0
		t.Cc[syscall.VMIN], t.Cc[syscall.VTIME] = 1, 0
		t.Cflag &^= rateMask | syscall.CSIZE | syscall.PARENB | syscall.PARODD | syscall.CSTOPB | rtsCts
		t.Cflag |= syscall.CREAD | syscall.CLOCAL | rates[p.rate]
		t.Ispeed, t.Ospeed = rates[p.rate], rates[p.rate]
		if t.Cflag |= syscall.CS8; p.bits == 7 {
			t.Cflag = t.Cflag&^syscall.CSIZE | syscall.CS7
		}
		switch p.parity {
		case 'E':
			t.Cflag |= syscall.PARENB
		case 'O':
			t.Cflag |= syscall.PARENB | syscall.PARODD
		}
		if p.stop == 2 {
			t.Cflag |= syscall.CSTOPB
		}
		if p.rts {
			t.Cflag |= rtsCts
		}
		_, _, errno = syscall.Syscall(syscall.SYS_IOCTL, fd, syscall.TCSETS, uintptr(unsafe.Pointer(&t)))
	}); err != nil {
		return err
	}
	if errno != 0 {
		return fmt.Errorf("cannot configure serial port: %s: %w", p.device, errno)
	}
	return nil
}
