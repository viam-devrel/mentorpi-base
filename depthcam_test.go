package main

import (
	"bytes"
	"context"
	"errors"
	"image/color"
	"image/jpeg"
	"strings"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/rimage"
)

// fakeFrames is a frameSource that serves queued buffers and records the call order.
type fakeFrames struct {
	frames chan []byte
	errs   chan error
	mu     sync.Mutex
	events []string
	nexts  int
}

func newFakeFrames() *fakeFrames {
	return &fakeFrames{frames: make(chan []byte, 16), errs: make(chan error, 1)}
}

func (f *fakeFrames) record(e string) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.events = append(f.events, e)
	if e == "next" {
		f.nexts++
	}
}

func (f *fakeFrames) Next(timeout time.Duration) ([]byte, bool, error) {
	f.record("next")
	defer f.record("next-end")
	select {
	case b := <-f.frames:
		return b, true, nil
	case err := <-f.errs:
		return nil, false, err
	case <-time.After(timeout):
		return nil, false, nil
	}
}

func (f *fakeFrames) Close() error { f.record("close"); return nil }

// closedAfterReader reports whether "close" was recorded once, after every Next call returned.
func (f *fakeFrames) closedAfterReader() bool {
	f.mu.Lock()
	defer f.mu.Unlock()
	n := len(f.events)
	if n == 0 || f.events[n-1] != "close" {
		return false
	}
	open := 0
	for _, e := range f.events[:n-1] {
		switch e {
		case "close":
			return false
		case "next":
			open++
		case "next-end":
			open--
		}
	}
	return open == 0
}

func useFakeFrames(t *testing.T, src *fakeFrames) {
	t.Helper()
	old, oldWait, oldPoll := openFrameSourceFn, depthFirstFrameWait, depthPollTimeout
	openFrameSourceFn = func(string) (frameSource, string, error) { return src, "/dev/video9", nil }
	depthPollTimeout = 10 * time.Millisecond
	t.Cleanup(func() { openFrameSourceFn, depthFirstFrameWait, depthPollTimeout = old, oldWait, oldPoll })
}

func newTestDepthCam(t *testing.T, frame []byte) (*depthCamera, *fakeFrames) {
	t.Helper()
	src := newFakeFrames()
	useFakeFrames(t, src)
	src.frames <- frame
	cam, err := newDepthCamera(context.Background(), camera.Named("depth"), depthCameraConfig{}, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { cam.Close(context.Background()) })
	return cam, src
}

// The HP60C's JPEG is vertically flipped (checked on the M1: a can's label read upside down, and
// still backwards after a 180° rotation), so the colour output is flipped top to bottom. Depth is
// already upright (on the M1 the near floor is at the bottom) and is not flipped. Depth varies in
// both axes so a 180° rotation would fail too.
func TestDepthCamImages(t *testing.T) {
	jpg := bandsJPEG(t, color.RGBA{220, 30, 30, 255}, color.RGBA{30, 30, 220, 255}) // sensor: red top, blue bottom
	quadrants := func(r, c int) uint16 {
		d := uint16(1000)
		if r >= hpHeight/2 {
			d += 1000
		}
		if c >= hpWidth/2 {
			d += 500
		}
		return d
	}
	cam, _ := newTestDepthCam(t, buildHP60C(t, testCalib(500, 500), jpg, quadrants))
	ctx := context.Background()

	imgs, meta, err := cam.Images(ctx, nil, nil)
	if err != nil {
		t.Fatal(err)
	}
	if len(imgs) != 2 || imgs[0].SourceName != "color" || imgs[1].SourceName != "depth" {
		t.Fatalf("got %d images %v", len(imgs), imgs)
	}
	if imgs[0].MimeType() != "image/jpeg" {
		t.Errorf("colour MIME %q", imgs[0].MimeType())
	}
	b, _ := imgs[0].Bytes(ctx)
	ci, err := jpeg.Decode(bytes.NewReader(b))
	if err != nil {
		t.Fatal(err)
	}
	if r, _, bl, _ := ci.At(320, 100).RGBA(); bl>>8 < 180 || r>>8 > 80 {
		t.Errorf("colour at top = %d,%d, want blue (the sensor's bottom)", r>>8, bl>>8)
	}
	if r, _, bl, _ := ci.At(320, 380).RGBA(); r>>8 < 180 || bl>>8 > 80 {
		t.Errorf("colour at bottom = %d,%d, want red (the sensor's top)", r>>8, bl>>8)
	}
	di, err := imgs[1].Image(ctx)
	if err != nil {
		t.Fatal(err)
	}
	dm, ok := di.(*rimage.DepthMap)
	if !ok || imgs[1].MimeType() != "image/vnd.viam.dep" {
		t.Fatalf("depth is %T %q", di, imgs[1].MimeType())
	}
	// Depth keeps the sensor's orientation: top-left 1000, top-right 1500, bottom-left 2000.
	if tl, tr, bl := dm.GetDepth(100, 100), dm.GetDepth(540, 100), dm.GetDepth(100, 380); tl != 1000 || tr != 1500 || bl != 2000 {
		t.Errorf("depth top-left %d top-right %d bottom-left %d, want 1000, 1500, 2000", tl, tr, bl)
	}
	if meta.CapturedAt.IsZero() {
		t.Error("CapturedAt not set")
	}

	only, _, err := cam.Images(ctx, []string{"depth"}, nil)
	if err != nil || len(only) != 1 || only[0].SourceName != "depth" {
		t.Errorf("filter depth: %v %v", only, err)
	}
	if _, _, err := cam.Images(ctx, []string{"ir"}, nil); err == nil || !strings.Contains(err.Error(), `"color"`) {
		t.Errorf("unknown source: err %v", err)
	}
}

func TestDepthCamPointCloudAndProperties(t *testing.T) {
	// Equal f: the point's colour pixel is its depth pixel, read from the flipped JPEG's mirrored
	// row. JPEG red top, blue bottom: depth row 400 (bottom) reads JPEG row 79, red.
	c := testCalib(500, 500)
	jpg := bandsJPEG(t, color.RGBA{220, 30, 30, 255}, color.RGBA{30, 30, 220, 255})
	only := func(r, col int) uint16 {
		if r == 400 && col == 100 {
			return 1500
		}
		return 0
	}
	cam, _ := newTestDepthCam(t, buildHP60C(t, c, jpg, only))
	ctx := context.Background()
	pc, err := cam.NextPointCloud(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	if pc.Size() != 1 {
		t.Fatalf("%d points, want 1", pc.Size())
	}
	// Sensor pixel (r=400, c=100) is at x = (100−320)/500·1500 = −660, y = (400−240)/500·1500 = 480
	// in the optical frame (y down, so a low point has positive y).
	d, ok := pc.At(-660, 480, 1500)
	if !ok || !d.HasColor() {
		t.Fatal("no coloured point at (-660,480,1500)")
	}
	if r, g, b := d.RGB255(); r < 180 || g > 80 || b > 80 {
		t.Errorf("point colour %d,%d,%d, want red (JPEG row 79, mirrored from 400)", r, g, b)
	}

	p, err := cam.Properties(ctx)
	if err != nil {
		t.Fatal(err)
	}
	in := p.IntrinsicParams
	// The calibration's principal point is in the upright frame the colour output uses.
	if !p.SupportsPCD || in == nil || in.Fx != 500 || in.Ppx != 320 || in.Ppy != 240 || in.Width != 640 || in.Height != 480 {
		t.Errorf("properties %+v intrinsics %+v", p, in)
	}

}

func TestDepthCamSkipsInvalidFrames(t *testing.T) {
	jpg := solidJPEG(t, color.Gray{90})
	cam, src := newTestDepthCam(t, buildHP60C(t, testCalib(500, 500), jpg, flat(800)))
	good, _, err := cam.Images(context.Background(), []string{"color"}, nil)
	if err != nil {
		t.Fatal(err)
	}
	want, _ := good[0].Bytes(context.Background())
	before := func() int { src.mu.Lock(); defer src.mu.Unlock(); return src.nexts }()
	src.frames <- []byte("not a frame")
	eventually(t, func() bool { src.mu.Lock(); defer src.mu.Unlock(); return src.nexts > before+1 })
	imgs, _, err := cam.Images(context.Background(), []string{"color"}, nil)
	if err != nil {
		t.Fatal(err)
	}
	if b, _ := imgs[0].Bytes(context.Background()); !bytes.Equal(b, want) {
		t.Error("invalid frame replaced the last good one")
	}
}

func TestDepthCamStaleAndFatal(t *testing.T) {
	jpg := solidJPEG(t, color.Gray{90})
	cam, src := newTestDepthCam(t, buildHP60C(t, testCalib(500, 500), jpg, flat(800)))
	old := depthStaleAfter
	t.Cleanup(func() { depthStaleAfter = old })
	depthStaleAfter = 0
	time.Sleep(time.Millisecond)
	if _, _, err := cam.Images(context.Background(), nil, nil); err == nil || !strings.Contains(err.Error(), "stale") {
		t.Errorf("stale: err %v", err)
	}
	depthStaleAfter = old

	src.errs <- errors.New("no such device")
	eventually(t, func() bool {
		_, _, err := cam.Images(context.Background(), nil, nil)
		return err != nil && strings.Contains(err.Error(), "restart the module")
	})
}

func TestDepthCamColorOnlySkipsDepth(t *testing.T) {
	jpg := solidJPEG(t, color.Gray{90})
	frame := buildHP60C(t, testCalib(500, 500), jpg, flat(800))
	cam, _ := newTestDepthCam(t, frame)
	cam.latest.Load().f.depthRaw = nil // any depth decode would now panic
	imgs, _, err := cam.Images(context.Background(), []string{"color"}, nil)
	if err != nil || len(imgs) != 1 || imgs[0].SourceName != "color" {
		t.Fatalf("color only: %v %v", imgs, err)
	}
}

func TestDepthCamFirstFrameCancelled(t *testing.T) {
	src := newFakeFrames()
	useFakeFrames(t, src)
	ctx, cancel := context.WithCancel(context.Background())
	cancel()
	_, err := newDepthCamera(ctx, camera.Named("depth"), depthCameraConfig{}, logging.NewTestLogger(t))
	if !errors.Is(err, context.Canceled) {
		t.Fatalf("err %v, want context.Canceled", err)
	}
	if !src.closedAfterReader() {
		t.Errorf("source closed before the reader stopped: %v", src.events)
	}
}

func TestDepthCamFirstFrameTimeout(t *testing.T) {
	src := newFakeFrames()
	useFakeFrames(t, src)
	depthFirstFrameWait = 50 * time.Millisecond
	_, err := newDepthCamera(context.Background(), camera.Named("depth"), depthCameraConfig{}, logging.NewTestLogger(t))
	if err == nil || !strings.Contains(err.Error(), "no valid frame") {
		t.Fatalf("err %v, want first-frame timeout", err)
	}
	if !src.closedAfterReader() {
		t.Errorf("source closed before the reader stopped: %v", src.events)
	}
}

func TestDepthCamCloseOrder(t *testing.T) {
	jpg := solidJPEG(t, color.Gray{90})
	cam, src := newTestDepthCam(t, buildHP60C(t, testCalib(500, 500), jpg, flat(800)))
	if err := cam.Close(context.Background()); err != nil {
		t.Fatal(err)
	}
	if err := cam.Close(context.Background()); err != nil {
		t.Fatal("second Close:", err)
	}
	if !src.closedAfterReader() {
		t.Errorf("close order wrong: %v", src.events)
	}
	if _, _, err := cam.Images(context.Background(), nil, nil); err == nil || !strings.Contains(err.Error(), "closed") {
		t.Errorf("Images after Close: err %v, want closed", err)
	}
}

func TestDepthCamFatalBeforeFirstFrame(t *testing.T) {
	src := newFakeFrames()
	useFakeFrames(t, src)
	src.errs <- errors.New("no such device")
	start := time.Now()
	_, err := newDepthCamera(context.Background(), camera.Named("depth"), depthCameraConfig{}, logging.NewTestLogger(t))
	if err == nil || !strings.Contains(err.Error(), "restart the module") {
		t.Fatalf("err %v, want fatal reader error", err)
	}
	if d := time.Since(start); d > time.Second {
		t.Errorf("took %s, should fail fast rather than wait for the first-frame timeout", d)
	}
	if !src.closedAfterReader() {
		t.Errorf("source closed before the reader stopped: %v", src.events)
	}
}

// Properties must report the colour camera's intrinsics, not the depth camera's.
func TestDepthCamPropertiesAreColour(t *testing.T) {
	jpg := solidJPEG(t, color.Gray{90})
	cam, _ := newTestDepthCam(t, buildHP60C(t, testCalib(500, 665), jpg, flat(1000)))
	p2, err := cam.Properties(context.Background())
	if err != nil {
		t.Fatal(err)
	}
	if in := p2.IntrinsicParams; in == nil || in.Fx != 665 || in.Fy != 665 || in.Ppx != 320 || in.Ppy != 240 {
		t.Errorf("intrinsics %+v, want the colour camera's (fx 665)", in)
	}
}

func TestDepthCamTimeoutReportsRejection(t *testing.T) {
	src := newFakeFrames()
	useFakeFrames(t, src)
	for i := 0; i < 8; i++ {
		src.frames <- []byte("not a frame")
	}
	depthFirstFrameWait = 50 * time.Millisecond
	_, err := newDepthCamera(context.Background(), camera.Named("depth"), depthCameraConfig{}, logging.NewTestLogger(t))
	if err == nil || !strings.Contains(err.Error(), "last frame rejected") {
		t.Fatalf("err %v, want it to say why frames were rejected", err)
	}
}
