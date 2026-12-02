package main

import (
	"bytes"
	"context"
	"errors"
	"io"
	"math"
	"os"
	"strings"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/pointcloud"
	"google.golang.org/protobuf/types/known/structpb"
)

func newTestLidar(t *testing.T) (*serialLidar, *fakePort) {
	t.Helper()
	port := newFakePort()
	old := openLidar
	openLidar = func(string) (io.ReadWriteCloser, error) { return port, nil }
	t.Cleanup(func() { openLidar = old })
	l, err := newLidar(camera.Named("lidar"), lidarConfig{})
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { l.Close(context.Background()) })
	return l, port
}

// sendRevolution sends 12 packets of 12 points covering 0–357.5°, then one packet at 0° that
// closes the revolution.
func sendRevolution(t *testing.T, port *fakePort, dist uint16) {
	t.Helper()
	for k := uint16(0); k < 12; k++ {
		port.send(t, ldTestPacket(k*3000, k*3000+2750, allDist(dist)))
	}
	port.send(t, ldTestPacket(0, 2750, allDist(dist)))
}

func TestLidarPublishesRevolutionOnWrap(t *testing.T) {
	l, port := newTestLidar(t)
	ctx := context.Background()
	if _, err := l.NextPointCloud(ctx, nil); err == nil {
		t.Fatal("want no-data error before the first revolution")
	}
	sendRevolution(t, port, 1000)
	eventually(t, func() bool { pc, err := l.NextPointCloud(ctx, nil); return err == nil && pc.Size() == 144 })
}

func TestLidarClockwiseBecomesCCWInMillimetres(t *testing.T) {
	l, port := newTestLidar(t)
	port.send(t, ldTestPacket(9000, 9000, allDist(1000)))   // 12 returns at LD19 90° (clockwise)
	port.send(t, ldTestPacket(18000, 18000, allDist(1000))) // 180° -> (-1000, 0)
	port.send(t, ldTestPacket(0, 0, allDist(1000)))         // wrap closes it
	var pc pointcloud.PointCloud
	eventually(t, func() bool { var err error; pc, err = l.NextPointCloud(context.Background(), nil); return err == nil })
	var got90, got180 bool
	pc.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
		switch {
		case within(p.X, 0, 1e-6) && within(p.Y, -1000, 1e-6) && p.Z == 0:
			got90 = true
		case within(p.X, -1000, 1e-6) && within(p.Y, 0, 1e-6) && p.Z == 0:
			got180 = true
		default:
			t.Errorf("point %v, want (0, -1000, 0) or (-1000, 0, 0) mm", p)
		}
		return true
	})
	if !got90 || !got180 {
		t.Errorf("missing points: 90°=%v 180°=%v", got90, got180)
	}
	var buf bytes.Buffer
	if err := pointcloud.ToPCD(pc, &buf, pointcloud.PCDAscii); err != nil {
		t.Fatal(err)
	}
	if !strings.Contains(buf.String(), "0.000000 -1.000000 0.000000") {
		t.Errorf("PCD not in meters:\n%s", buf.String())
	}
}

func TestLidarStale(t *testing.T) {
	old := lidarStaleAfter
	lidarStaleAfter = 30 * time.Millisecond
	defer func() { lidarStaleAfter = old }()
	l, port := newTestLidar(t)
	sendRevolution(t, port, 1000)
	eventually(t, func() bool { _, err := l.NextPointCloud(context.Background(), nil); return err == nil })
	time.Sleep(60 * time.Millisecond)
	if _, err := l.NextPointCloud(context.Background(), nil); err == nil {
		t.Error("want stale error")
	}
}

func TestLidarReadErrorStored(t *testing.T) {
	l, port := newTestLidar(t)
	port.w.CloseWithError(errors.New("unplugged"))
	eventually(t, func() bool {
		_, err := l.NextPointCloud(context.Background(), nil)
		return err != nil && strings.Contains(err.Error(), "unplugged")
	})
}

func TestLidarCameraContract(t *testing.T) {
	l, _ := newTestLidar(t)
	ctx := context.Background()
	if _, _, err := l.Images(ctx, nil, nil); err == nil {
		t.Error("Images: want error")
	}
	p, err := l.Properties(ctx)
	if err != nil || !p.SupportsPCD {
		t.Errorf("Properties %+v %v", p, err)
	}
	if g, err := l.Geometries(ctx, nil); g != nil || err != nil {
		t.Errorf("Geometries %v %v", g, err)
	}
}

func TestLidarCloseStopsReader(t *testing.T) {
	l, port := newTestLidar(t)
	if err := l.Close(context.Background()); err != nil {
		t.Fatal(err)
	}
	if !port.closed.Load() {
		t.Error("port not closed")
	}
	select {
	case <-l.done:
	default:
		t.Error("reader still running")
	}
	l.Close(context.Background()) // second Close is a no-op
}

func TestLidarAssemblerEqualStartDoesNotClose(t *testing.T) {
	var asm ldAssembler
	var dec ldDecoder
	for i := 0; i < 2; i++ {
		for _, pk := range dec.feed(ldTestPacket(1000, 2100, allDist(500))) {
			if rev := asm.add(pk); rev != nil {
				t.Errorf("packet %d closed a revolution", i)
			}
		}
	}
}

// TestLidarGoldenCapture replays raw bytes recorded from a real LD19 (spec 2 bench item 3).
func TestLidarGoldenCapture(t *testing.T) {
	raw, err := os.ReadFile("testdata/ld19.bin")
	if errors.Is(err, os.ErrNotExist) {
		t.Skip("testdata/ld19.bin not recorded yet (spec 2 bench item 3)")
	}
	if err != nil {
		t.Fatal(err)
	}
	var dec ldDecoder
	var asm ldAssembler
	var revs [][]ldPoint
	for _, pk := range dec.feed(raw) {
		if rev := asm.add(pk); rev != nil {
			revs = append(revs, rev)
		}
	}
	if len(revs) < 3 {
		t.Fatalf("%d revolutions in capture, want ≥ 3", len(revs))
	}
	for i, rev := range revs[1:] { // the first may be partial
		if n := len(rev); n < 400 || n > 520 {
			t.Errorf("revolution %d: %d points, want 400–520", i+1, n)
		}
	}
}

func TestLidarStartsAndStopsScan(t *testing.T) {
	l, port := newTestLidar(t)
	port.mu.Lock()
	got := append([]byte(nil), port.out.Bytes()...)
	port.mu.Unlock()
	if !bytes.Equal(got, ydStartScan) {
		t.Fatalf("after open wrote % x, want % x", got, ydStartScan)
	}
	l.Close(context.Background())
	port.mu.Lock()
	defer port.mu.Unlock()
	if want := append(append([]byte(nil), ydStartScan...), ydStopScan...); !bytes.Equal(port.out.Bytes(), want) {
		t.Fatalf("after close wrote % x, want % x", port.out.Bytes(), want)
	}
}

// scanOf fetches get_laser_scan and returns its single scan message, ranges and age.
func scanOf(t *testing.T, l *serialLidar) (map[string]interface{}, []float64, float64) {
	t.Helper()
	out, err := l.DoCommand(context.Background(), map[string]interface{}{"command": "get_laser_scan"})
	if err != nil {
		t.Fatal(err)
	}
	if _, err := structpb.NewStruct(out); err != nil { // DoCommand replies travel as a Struct
		t.Fatalf("reply is not Struct-encodable: %v", err)
	}
	scans, ok := out["scans"].([]interface{})
	if !ok || len(scans) != 1 {
		t.Fatalf("scans = %#v", out["scans"])
	}
	entry := scans[0].(map[string]interface{})
	msg := entry["message"].(map[string]interface{})
	raw := msg["ranges"].([]interface{})
	ranges := make([]float64, len(raw))
	for i, r := range raw {
		ranges[i] = r.(float64)
	}
	return msg, ranges, entry["age_s"].(float64)
}

// get_laser_scan serves nav-stack's LaserScan shape: CCW angles from −π, metres, 0 = no return.
func TestLidarLaserScan(t *testing.T) {
	l, port := newTestLidar(t)
	if _, err := l.DoCommand(context.Background(), map[string]interface{}{"command": "get_laser_scan"}); err == nil {
		t.Fatal("want no-data error before the first revolution")
	}
	d := allDist(0)
	d[0] = 1000
	port.send(t, ldTestPacket(9000, 9000, d)) // one return at 90° clockwise = −90° CCW
	d[0] = 2000
	port.send(t, ldTestPacket(18000, 18000, d)) // 180°: ±π, the first bin
	d[0], d[1] = 1500, 700
	port.send(t, ldTestPacket(34000, 34010, d))  // two returns in one bin (340°, 340.1°): nearest wins
	port.send(t, ldTestPacket(0, 0, allDist(0))) // wrap closes the revolution
	eventually(t, func() bool { _, err := l.NextPointCloud(context.Background(), nil); return err == nil })

	msg, ranges, age := scanOf(t, l)
	inc := 2 * math.Pi / 720
	if len(ranges) != 720 || msg["angle_min"] != -math.Pi || math.Abs(msg["angle_increment"].(float64)-inc) > 1e-12 {
		t.Fatalf("shape: %d ranges, angle_min %v, increment %v", len(ranges), msg["angle_min"], msg["angle_increment"])
	}
	if f := msg["header"].(map[string]interface{})["frame_id"]; f != "mentorpi_lidar" {
		t.Errorf("frame_id %v", f)
	}
	if age < 0 || age > 1 {
		t.Errorf("age_s %v", age)
	}
	bin := func(ccwDeg float64) int { return int(math.Round((ccwDeg*math.Pi/180+math.Pi)/inc)) % 720 }
	for _, c := range []struct {
		ccw  float64
		want float64
	}{{-90, 1.0}, {-180, 2.0}, {20, 0.7}} {
		if got := ranges[bin(c.ccw)]; got != c.want {
			t.Errorf("range at %v° CCW = %v, want %v", c.ccw, got, c.want)
		}
	}
	nonzero := 0
	for _, r := range ranges {
		if r != 0 {
			nonzero++
		}
	}
	if nonzero != 3 {
		t.Errorf("%d non-zero bins, want 3", nonzero)
	}

	if _, err := l.DoCommand(context.Background(), map[string]interface{}{"command": "reboot"}); err == nil {
		t.Error("unknown command: want error")
	}
}
