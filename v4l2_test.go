package main

import (
	"encoding/binary"
	"os"
	"path/filepath"
	"testing"
)

func TestIoctlNumbers(t *testing.T) {
	for name, c := range map[string]struct{ got, want uintptr }{
		"QUERYCAP":  {vidiocQueryCap, 0x80685600},
		"S_FMT":     {vidiocSFmt, 0xc0d05605},
		"REQBUFS":   {vidiocReqBufs, 0xc0145608},
		"QUERYBUF":  {vidiocQueryBuf, 0xc0585609},
		"QBUF":      {vidiocQBuf, 0xc058560f},
		"DQBUF":     {vidiocDQBuf, 0xc0585611},
		"STREAMON":  {vidiocStreamOn, 0x40045612},
		"STREAMOFF": {vidiocStreamOff, 0x40045613},
	} {
		if c.got != c.want {
			t.Errorf("%s = %#x, want %#x", name, c.got, c.want)
		}
	}
}

func TestV4L2Marshalling(t *testing.T) {
	le := binary.LittleEndian
	f := newPixFormat(640, 642, fourccMJPG)
	if le.Uint32(f[0:]) != 1 || le.Uint32(f[8:]) != 640 || le.Uint32(f[12:]) != 642 || le.Uint32(f[16:]) != fourccMJPG || le.Uint32(f[20:]) != 0 {
		t.Errorf("format bytes wrong: % x", f[:24])
	}
	le.PutUint32(f[8:], 1280)
	le.PutUint32(f[12:], 720)
	if w, h, cc := f.pix(); w != 1280 || h != 720 || cc != fourccMJPG {
		t.Errorf("pix() = %d %d %#x", w, h, cc)
	}

	r := newReqBufs(4)
	if le.Uint32(r[0:]) != 4 || le.Uint32(r[4:]) != 1 || le.Uint32(r[8:]) != 1 {
		t.Errorf("reqbufs bytes wrong: % x", r[:])
	}
	le.PutUint32(r[0:], 3)
	if r.count() != 3 {
		t.Errorf("count() = %d", r.count())
	}

	b := newBuffer(2)
	if le.Uint32(b[0:]) != 2 || le.Uint32(b[4:]) != 1 || le.Uint32(b[60:]) != 1 {
		t.Errorf("buffer bytes wrong")
	}
	le.PutUint32(b[8:], 631000)
	le.PutUint32(b[12:], v4l2BufFlagError)
	le.PutUint32(b[64:], 0x1000)
	le.PutUint32(b[72:], 700000)
	if b.index() != 2 || b.bytesUsed() != 631000 || b.flags() != v4l2BufFlagError || b.offset() != 0x1000 || b.length() != 700000 {
		t.Errorf("buffer accessors wrong")
	}

	var c capability
	le.PutUint32(c[84:], v4l2CapVideoCapture|v4l2CapStreaming) // no DEVICE_CAPS flag: use capabilities
	le.PutUint32(c[88:], 0)
	if !isStreamingCapture(c.deviceCaps()) {
		t.Error("fallback to capabilities failed")
	}
	le.PutUint32(c[84:], v4l2CapDeviceCaps|v4l2CapVideoCapture|v4l2CapStreaming)
	le.PutUint32(c[88:], 0x00800000) // metadata node: no VIDEO_CAPTURE
	if isStreamingCapture(c.deviceCaps()) {
		t.Error("device_caps ignored when DEVICE_CAPS is set")
	}
	if isStreamingCapture(v4l2CapVideoCapture) || isStreamingCapture(v4l2CapStreaming) || !isStreamingCapture(v4l2CapVideoCapture|v4l2CapStreaming) {
		t.Error("isStreamingCapture must require both bits")
	}
	if fourccString(fourccMJPG) != "MJPG" {
		t.Errorf("fourccString = %q", fourccString(fourccMJPG))
	}
}

// fakeSysfs builds root/videoN/device -> usb/<dev>/<if> with idVendor/idProduct on <dev>.
func fakeSysfs(t *testing.T, nodes map[string][2]string) string {
	t.Helper()
	dir := t.TempDir()
	root := filepath.Join(dir, "video4linux")
	for name, id := range nodes {
		usb := filepath.Join(dir, "usb", name+"-dev")
		iface := filepath.Join(usb, "1-1:1.0")
		must(t, os.MkdirAll(iface, 0o755))
		must(t, os.WriteFile(filepath.Join(usb, "idVendor"), []byte(id[0]+"\n"), 0o644))
		must(t, os.WriteFile(filepath.Join(usb, "idProduct"), []byte(id[1]+"\n"), 0o644))
		must(t, os.MkdirAll(filepath.Join(root, name), 0o755))
		must(t, os.Symlink(iface, filepath.Join(root, name, "device")))
	}
	return root
}

func must(t *testing.T, err error) {
	t.Helper()
	if err != nil {
		t.Fatal(err)
	}
}

func TestFindHP60C(t *testing.T) {
	root := fakeSysfs(t, map[string][2]string{
		"video0":  {"1bcf", "2284"}, // another webcam
		"video1":  {"3482", "6723"}, // HP60C metadata node
		"video1a": {"3482", "0001"}, // same vendor, other product: must be skipped
		"video2":  {"3482", "6723"}, // HP60C capture node
	})
	capture := map[string]bool{"/dev/video0": true, "/dev/video1a": true, "/dev/video2": true}
	got, err := findHP60C(root, func(dev string) bool { return capture[dev] })
	if err != nil || got != "/dev/video2" {
		t.Fatalf("findHP60C = %q, %v; want /dev/video2", got, err)
	}
	if _, err := findHP60C(root, func(string) bool { return false }); err == nil {
		t.Error("no capture node: want error")
	}
	if _, err := findHP60C(filepath.Join(root, "missing"), func(string) bool { return true }); err == nil {
		t.Error("missing root: want error")
	}
}
