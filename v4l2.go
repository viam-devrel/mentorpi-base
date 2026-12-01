package main

import (
	"encoding/binary"
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"strings"
	"time"
)

// V4L2 on 64-bit Linux, little-endian: the offsets are that layout. Structs are byte arrays with fields
// at the offsets listed in the accessors below, so their layout is explicit and testable on any OS.
const (
	iocWrite = 1
	iocRead  = 2

	v4l2CapVideoCapture = 0x1
	v4l2CapStreaming    = 0x04000000
	v4l2CapDeviceCaps   = 0x80000000
	v4l2BufTypeCapture  = 1
	v4l2MemoryMMAP      = 1
	v4l2BufFlagError    = 0x40
	fourccMJPG          = 0x47504a4d // 'M','J','P','G'

	sizeofCapability = 104
	sizeofFormat     = 208
	sizeofReqBufs    = 20
	sizeofBuffer     = 88
)

// frameSource delivers raw composite buffers. Next waits up to timeout; ok=false with err=nil
// means no frame (timeout, EAGAIN, EINTR, error-flagged buffer). The slice is the caller's.
// Close runs only after the reader has stopped calling Next.
type frameSource interface {
	Next(timeout time.Duration) (buf []byte, ok bool, err error)
	Close() error
}

func ioc(dir, nr, size uintptr) uintptr { return dir<<30 | size<<16 | 'V'<<8 | nr }

var (
	vidiocQueryCap  = ioc(iocRead, 0, sizeofCapability)
	vidiocSFmt      = ioc(iocRead|iocWrite, 5, sizeofFormat)
	vidiocReqBufs   = ioc(iocRead|iocWrite, 8, sizeofReqBufs)
	vidiocQueryBuf  = ioc(iocRead|iocWrite, 9, sizeofBuffer)
	vidiocQBuf      = ioc(iocRead|iocWrite, 15, sizeofBuffer)
	vidiocDQBuf     = ioc(iocRead|iocWrite, 17, sizeofBuffer)
	vidiocStreamOn  = ioc(iocWrite, 18, 4)
	vidiocStreamOff = ioc(iocWrite, 19, 4)
)

var le = binary.LittleEndian

type capability [sizeofCapability]byte

// deviceCaps returns device_caps when the driver says it's valid, else capabilities.
func (c *capability) deviceCaps() uint32 {
	caps := le.Uint32(c[84:])
	if caps&v4l2CapDeviceCaps != 0 {
		return le.Uint32(c[88:])
	}
	return caps
}

func isStreamingCapture(caps uint32) bool {
	return caps&v4l2CapVideoCapture != 0 && caps&v4l2CapStreaming != 0
}

// format is v4l2_format; fmt.pix starts at 8 because the union is 8-byte aligned.
type format [sizeofFormat]byte

func newPixFormat(w, h, fourcc uint32) *format {
	f := new(format)
	le.PutUint32(f[0:], v4l2BufTypeCapture)
	le.PutUint32(f[8:], w)
	le.PutUint32(f[12:], h)
	le.PutUint32(f[16:], fourcc)
	le.PutUint32(f[20:], 0) // V4L2_FIELD_ANY
	return f
}

func (f *format) pix() (w, h, fourcc uint32) {
	return le.Uint32(f[8:]), le.Uint32(f[12:]), le.Uint32(f[16:])
}

type reqBufs [sizeofReqBufs]byte

func newReqBufs(count uint32) *reqBufs {
	r := new(reqBufs)
	le.PutUint32(r[0:], count)
	le.PutUint32(r[4:], v4l2BufTypeCapture)
	le.PutUint32(r[8:], v4l2MemoryMMAP)
	return r
}

func (r *reqBufs) count() uint32 { return le.Uint32(r[0:]) }

type v4l2Buffer [sizeofBuffer]byte

func newBuffer(index uint32) *v4l2Buffer {
	b := new(v4l2Buffer)
	le.PutUint32(b[0:], index)
	le.PutUint32(b[4:], v4l2BufTypeCapture)
	le.PutUint32(b[60:], v4l2MemoryMMAP)
	return b
}

func (b *v4l2Buffer) index() uint32     { return le.Uint32(b[0:]) }
func (b *v4l2Buffer) bytesUsed() uint32 { return le.Uint32(b[8:]) }
func (b *v4l2Buffer) flags() uint32     { return le.Uint32(b[12:]) }
func (b *v4l2Buffer) offset() uint32    { return le.Uint32(b[64:]) }
func (b *v4l2Buffer) length() uint32    { return le.Uint32(b[72:]) }

func fourccString(cc uint32) string {
	return string([]byte{byte(cc), byte(cc >> 8), byte(cc >> 16), byte(cc >> 24)})
}

// findHP60C returns the first /dev/videoN under root (normally /sys/class/video4linux) whose USB
// device is the HP60C and which isCapture accepts. The HP60C also exposes a metadata node.
func findHP60C(root string, isCapture func(dev string) bool) (string, error) {
	entries, err := os.ReadDir(root)
	if err != nil {
		return "", fmt.Errorf("list %s: %w", root, err)
	}
	// ReadDir sorts lexically (video10 before video2), so with several HP60Cs "first" is lexically first.
	for _, e := range entries {
		iface, err := filepath.EvalSymlinks(filepath.Join(root, e.Name(), "device"))
		if err != nil {
			continue
		}
		usb := filepath.Dir(iface)
		if readSysID(usb, "idVendor") == hpVendor && readSysID(usb, "idProduct") == hpProduct {
			if dev := "/dev/" + e.Name(); isCapture(dev) {
				return dev, nil
			}
		}
	}
	return "", errors.New("no HP60C depth camera (USB 3482:6723) found; is it plugged in? set video_path to choose a device")
}

func readSysID(dir, name string) string {
	b, _ := os.ReadFile(filepath.Join(dir, name))
	return strings.ToLower(strings.TrimSpace(string(b)))
}
