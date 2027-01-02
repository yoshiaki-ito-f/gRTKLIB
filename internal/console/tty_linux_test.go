package console

import (
	"context"
	"fmt"
	"os"
	"syscall"
	"testing"
	"time"
	"unsafe"
)

// 手元の端末で操作し、終わると端末の設定を元に戻す。
func TestLocalConsole(t *testing.T) {
	m, err := os.OpenFile("/dev/ptmx", os.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK, 0)
	if err != nil {
		t.Skip("疑似端末がありません:", err)
	}
	defer m.Close()
	raw, err := m.SyscallConn()
	if err != nil {
		t.Fatal(err)
	}
	ioctl := func(req uintptr, p unsafe.Pointer) {
		_ = raw.Control(func(fd uintptr) {
			if _, _, e := syscall.Syscall(syscall.SYS_IOCTL, fd, req, uintptr(p)); e != 0 {
				t.Skip("疑似端末を使えません:", e)
			}
		})
	}
	var lock, n uint32
	ioctl(syscall.TIOCSPTLCK, unsafe.Pointer(&lock))
	ioctl(syscall.TIOCGPTN, unsafe.Pointer(&n))
	slave := fmt.Sprintf("/dev/pts/%d", n)
	keep, err := os.OpenFile(slave, os.O_RDWR|syscall.O_NOCTTY, 0) // 設定を調べるために開いておく
	if err != nil {
		t.Skip(err)
	}
	defer keep.Close()
	var before, after syscall.Termios
	ioctl(syscall.TCGETS, unsafe.Pointer(&before))

	a, _ := newApp(t, "console-passwd=secret\n")
	done := make(chan error, 1)
	go func() { done <- a.Run(context.Background(), nil, slave) }()
	u := &user{t: t, c: m}
	u.expect("rtkrcv> ") // 手元ではパスワードを尋ねない
	u.send("\x04exit\r")
	u.expect("rtkrcv> ")
	u.send("!echo a$((1+1))b\r")
	u.expect("a2b\r\n")
	u.expect("rtkrcv> ")
	u.send("shutdown\r")
	select {
	case err := <-done:
		if err != nil {
			t.Error(err)
		}
	case <-time.After(20 * time.Second):
		t.Fatal("終わりません")
	}
	ioctl(syscall.TCGETS, unsafe.Pointer(&after))
	if before != after {
		t.Errorf("端末の設定が戻っていません\n%+v\n%+v", before, after)
	}
}
