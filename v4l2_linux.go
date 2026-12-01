//go:build linux

package main

import (
	"errors"
	"fmt"
	"time"
	"unsafe"

	"golang.org/x/sys/unix"
)

func openFrameSource(path string) (frameSource, string, error) {
	if path == "" {
		p, err := findHP60C("/sys/class/video4linux", isCaptureNode)
		if err != nil {
			return nil, "", err
		}
		path = p
	}
	s, err := openV4L2(path)
	return s, path, err
}

// ioctl retries EINTR. arg must point at the struct's first byte.
func ioctl(fd int, req uintptr, arg unsafe.Pointer) error {
	for {
		_, _, e := unix.Syscall(unix.SYS_IOCTL, uintptr(fd), req, uintptr(arg))
		switch e {
		case 0:
			return nil
		case unix.EINTR:
			continue
		default:
			return e
		}
	}
}

func isCaptureNode(dev string) bool {
	fd, err := unix.Open(dev, unix.O_RDWR|unix.O_NONBLOCK|unix.O_CLOEXEC, 0)
	if err != nil {
		return false
	}
	defer unix.Close(fd)
	var c capability
	return ioctl(fd, vidiocQueryCap, unsafe.Pointer(&c[0])) == nil && isStreamingCapture(c.deviceCaps())
}

type v4l2Source struct {
	fd        int
	bufs      [][]byte
	streaming bool
}

func openV4L2(path string) (*v4l2Source, error) {
	fd, err := unix.Open(path, unix.O_RDWR|unix.O_NONBLOCK|unix.O_CLOEXEC, 0)
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", path, err)
	}
	s := &v4l2Source{fd: fd}
	if err := s.start(path); err != nil {
		s.Close()
		return nil, err
	}
	return s, nil
}

func busyErr(path, op string, err error) error {
	if errors.Is(err, unix.EBUSY) {
		return fmt.Errorf("%s is busy: is another camera (e.g. a webcam component) using it?", path)
	}
	return fmt.Errorf("%s: %s: %w", path, op, err)
}

func (s *v4l2Source) start(path string) error {
	var c capability
	if err := ioctl(s.fd, vidiocQueryCap, unsafe.Pointer(&c[0])); err != nil {
		return fmt.Errorf("%s is not a V4L2 device: %w", path, err)
	}
	if !isStreamingCapture(c.deviceCaps()) {
		return fmt.Errorf("%s is not a streaming video capture device", path)
	}
	f := newPixFormat(hpFrameW, hpFrameH, fourccMJPG)
	if err := ioctl(s.fd, vidiocSFmt, unsafe.Pointer(&f[0])); err != nil {
		return busyErr(path, "set format", err)
	}
	if w, h, cc := f.pix(); w != hpFrameW || h != hpFrameH || cc != fourccMJPG {
		return fmt.Errorf("%s chose %dx%d %s, want %dx%d MJPG (is this an HP60C?); set video_path if the HP60C has another capture node", path, w, h, fourccString(cc), hpFrameW, hpFrameH)
	}
	rb := newReqBufs(4)
	if err := ioctl(s.fd, vidiocReqBufs, unsafe.Pointer(&rb[0])); err != nil {
		return busyErr(path, "request buffers", err)
	}
	n := rb.count()
	if n < 2 {
		return fmt.Errorf("%s: driver granted %d buffers, need at least 2", path, n)
	}
	for i := uint32(0); i < n; i++ {
		b := newBuffer(i)
		if err := ioctl(s.fd, vidiocQueryBuf, unsafe.Pointer(&b[0])); err != nil {
			return fmt.Errorf("%s: query buffer %d: %w", path, i, err)
		}
		m, err := unix.Mmap(s.fd, int64(b.offset()), int(b.length()), unix.PROT_READ|unix.PROT_WRITE, unix.MAP_SHARED)
		if err != nil {
			return fmt.Errorf("%s: map buffer %d: %w", path, i, err)
		}
		s.bufs = append(s.bufs, m)
		if err := ioctl(s.fd, vidiocQBuf, unsafe.Pointer(&b[0])); err != nil {
			return fmt.Errorf("%s: queue buffer %d: %w", path, i, err)
		}
	}
	typ := uint32(v4l2BufTypeCapture)
	if err := ioctl(s.fd, vidiocStreamOn, unsafe.Pointer(&typ)); err != nil {
		return fmt.Errorf("%s: start streaming: %w", path, err)
	}
	s.streaming = true
	return nil
}

func (s *v4l2Source) Next(timeout time.Duration) ([]byte, bool, error) {
	if s.fd < 0 {
		return nil, false, errors.New("frame source is closed")
	}
	fds := []unix.PollFd{{Fd: int32(s.fd), Events: unix.POLLIN}}
	ms := max(1, int(timeout/time.Millisecond))
	n, err := unix.Poll(fds, ms)
	if errors.Is(err, unix.EINTR) || n == 0 {
		return nil, false, nil
	}
	if err != nil {
		return nil, false, fmt.Errorf("poll: %w", err)
	}
	// vb2 raises POLLERR when no buffers are queued; Next always requeues before returning, so here it means a real device error.
	if fds[0].Revents&(unix.POLLERR|unix.POLLHUP|unix.POLLNVAL) != 0 {
		return nil, false, errors.New("device error or disconnected")
	}
	b := newBuffer(0)
	if err := ioctl(s.fd, vidiocDQBuf, unsafe.Pointer(&b[0])); err != nil {
		if errors.Is(err, unix.EAGAIN) {
			return nil, false, nil
		}
		return nil, false, fmt.Errorf("dequeue buffer: %w", err)
	}
	var out []byte
	if i := int(b.index()); b.flags()&v4l2BufFlagError == 0 && i < len(s.bufs) {
		out = append([]byte(nil), s.bufs[i][:min(int(b.bytesUsed()), len(s.bufs[i]))]...)
	}
	if err := ioctl(s.fd, vidiocQBuf, unsafe.Pointer(&b[0])); err != nil {
		return nil, false, fmt.Errorf("requeue buffer: %w", err)
	}
	return out, out != nil, nil
}

// Close stops streaming, unmaps and closes. The caller guarantees Next is no longer running.
func (s *v4l2Source) Close() error {
	if s.fd < 0 {
		return nil
	}
	if s.streaming {
		typ := uint32(v4l2BufTypeCapture)
		_ = ioctl(s.fd, vidiocStreamOff, unsafe.Pointer(&typ))
		s.streaming = false
	}
	for _, m := range s.bufs {
		_ = unix.Munmap(m)
	}
	s.bufs = nil
	err := unix.Close(s.fd)
	s.fd = -1
	return err
}
