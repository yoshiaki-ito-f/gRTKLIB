package stream

import (
	"fmt"
	"os"
	"path/filepath"
	"syscall"
	"testing"
	"time"
	"unsafe"

	"github.com/yoshiaki-ito-f/gRTKLIB/internal/config"
)

// openPTY は、シリアルの代わりに使う端末の組を開く。
func openPTY(t *testing.T) (master *os.File, slave string) {
	t.Helper()
	m, err := os.OpenFile("/dev/ptmx", os.O_RDWR|syscall.O_NOCTTY, 0)
	if err != nil {
		t.Skip("疑似端末がありません:", err)
	}
	ioctl := func(req uintptr, v *uint32) {
		if _, _, e := syscall.Syscall(syscall.SYS_IOCTL, m.Fd(), req, uintptr(unsafe.Pointer(v))); e != 0 {
			t.Skip("疑似端末を使えません:", e)
		}
	}
	var lock, n uint32
	ioctl(syscall.TIOCSPTLCK, &lock)
	ioctl(syscall.TIOCGPTN, &n)
	return m, fmt.Sprintf("/dev/pts/%d", n)
}

// シリアルの機器が抜けたことに気付き、挿し直したらまた読む。
func TestSerial(t *testing.T) {
	dev := filepath.Join(t.TempDir(), "gnss")
	m, slave := openPTY(t)
	if err := os.Symlink(slave, dev); err != nil {
		t.Fatal(err)
	}
	o := options()
	s := open(t, config.StreamSerial, dev+":115200:8:n:1:off", Read, o)
	if _, err := m.Write([]byte{1, 0, '\r', 0xFF}); err != nil {
		t.Fatal(err)
	}
	expect(t, s, "\x01\x00\r\xff")
	if err := s.SendCommand(t.Context(), "!BRATE 9600\nLOG"); err != nil {
		t.Fatal(err)
	}
	buf := make([]byte, 16)
	if n, err := m.Read(buf); err != nil || string(buf[:n]) != "LOG\r\n" {
		t.Errorf("%q %v", buf[:n], err)
	}

	m.Close()
	eventually(t, "切断", func() bool { return s.Status().State < Connected })
	if err := s.Write([]byte("x")); err == nil {
		t.Error("抜けた機器に書けています")
	}
	m, slave = openPTY(t)
	defer m.Close()
	if err := os.Remove(dev); err != nil {
		t.Fatal(err)
	}
	if err := os.Symlink(slave, dev); err != nil {
		t.Fatal(err)
	}
	eventually(t, "再接続", func() bool { return s.Status().State >= Connected })
	if _, err := m.Write([]byte("back")); err != nil {
		t.Fatal(err)
	}
	expect(t, s, "back")

	begin := time.Now()
	s.Close()
	if _, err := s.Read(); err == nil || time.Since(begin) > time.Second {
		t.Errorf("閉じても読み終わりません: %v", err)
	}
	if _, err := Open(config.StreamSerial, dev+"none", Read, o); err == nil {
		t.Error("無い機器を開けています")
	}
}
