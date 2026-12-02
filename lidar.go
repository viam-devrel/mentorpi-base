package main

import (
	"context"
	"errors"
	"fmt"
	"io"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"github.com/golang/geo/r3"
	"go.bug.st/serial"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var LidarModel = family.WithModel("lidar")

// Package-level so tests can swap them.
var (
	openLidar = func(path string) (io.ReadWriteCloser, error) {
		return serial.Open(path, &serial.Mode{BaudRate: 230400}) // 8N1 is the default
	}
	lidarStaleAfter = time.Second
)

type lidarConfig struct {
	SerialPath string `json:"serial_path,omitempty"`
	resource.TriviallyValidateConfig
}

func (c lidarConfig) path() string {
	if c.SerialPath == "" {
		return "/dev/ttyUSB0" // the lidar's USB adapter; prefer a udev symlink (README)
	}
	return c.SerialPath
}

func init() {
	resource.RegisterComponent(camera.API, LidarModel, resource.Registration[camera.Camera, *lidarConfig]{
		Constructor: func(_ context.Context, _ resource.Dependencies, conf resource.Config, _ logging.Logger) (camera.Camera, error) {
			cfg, err := resource.NativeConfig[*lidarConfig](conf)
			if err != nil {
				return nil, err
			}
			return newLidar(conf.ResourceName(), *cfg)
		},
	})
}

type revolution struct {
	points []ldPoint // clockwise degrees and mm, as measured
	at     time.Time
}

// ldAssembler groups packets into revolutions: a packet whose start angle is below the previous
// packet's closes the current revolution.
type ldAssembler struct {
	cur       []ldPoint
	prevStart float64
	started   bool
}

// add folds in a packet and returns the finished revolution when this packet closes one.
func (a *ldAssembler) add(pk ldPacket) []ldPoint {
	var done []ldPoint
	if a.started && pk.start < a.prevStart && len(a.cur) > 0 {
		done, a.cur = a.cur, make([]ldPoint, 0, len(a.cur))
	}
	a.started, a.prevStart = true, pk.start
	a.cur = append(a.cur, pk.points...)
	return done
}

// ldToXY converts a return to the lidar frame: the LD19 and YDLIDAR measure clockwise; the frame is
// CCW with +X on the 0° mark, +Z up, in millimetres (rdk point clouds are mm; ToPCD writes m).
func ldToXY(p ldPoint) r3.Vector {
	th := -p.angle * math.Pi / 180
	d := float64(p.distMM)
	return r3.Vector{X: d * math.Cos(th), Y: d * math.Sin(th)}
}

type serialLidar struct {
	resource.Named
	port      io.ReadWriteCloser
	done      chan struct{}
	rev       atomic.Pointer[revolution]
	readErr   atomic.Pointer[error]
	closeOnce sync.Once
}

var _ camera.Camera = (*serialLidar)(nil)

func newLidar(name resource.Name, cfg lidarConfig) (*serialLidar, error) {
	path := cfg.path()
	port, err := openLidar(path)
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", path, err)
	}
	// YDLIDAR start scan. The LD19 ignores input, and the M1's T-mini streams from power-on and
	// ignored commands on the bench, so this only matters for a YDLIDAR that waits to be told.
	if _, err := port.Write(ydStartScan); err != nil {
		port.Close()
		return nil, fmt.Errorf("start %s: %w", path, err)
	}
	l := &serialLidar{Named: name.AsNamed(), port: port, done: make(chan struct{})}
	go l.readLoop(path)
	return l, nil
}

func (l *serialLidar) readLoop(path string) {
	defer close(l.done)
	dec := newAutoDecoder()
	var asm ldAssembler
	buf := make([]byte, 512)
	for {
		n, err := l.port.Read(buf)
		for _, pk := range dec.feed(buf[:n]) {
			if pts := asm.add(pk); pts != nil {
				l.rev.Store(&revolution{points: pts, at: time.Now()})
			}
		}
		if err != nil {
			e := fmt.Errorf("lidar %s: %w (restart the module to reconnect)", path, err)
			l.readErr.Store(&e)
			return
		}
	}
}

// latest returns the newest revolution, or the read error, a no-data error, or a stale error.
func (l *serialLidar) latest() (*revolution, error) {
	if p := l.readErr.Load(); p != nil {
		return nil, *p
	}
	r := l.rev.Load()
	if r == nil {
		return nil, errors.New("no lidar revolution received yet (expects an LD19 or YDLIDAR T-mini at 230400 baud)")
	}
	if age := time.Since(r.at); age > lidarStaleAfter {
		return nil, fmt.Errorf("lidar data is stale (%s old)", age.Round(time.Millisecond))
	}
	return r, nil
}

func (l *serialLidar) NextPointCloud(context.Context, map[string]interface{}) (pointcloud.PointCloud, error) {
	r, err := l.latest()
	if err != nil {
		return nil, err
	}
	pc := pointcloud.NewBasicEmpty()
	for _, p := range r.points {
		if err := pc.Set(ldToXY(p), nil); err != nil {
			return nil, err
		}
	}
	return pc, nil
}

func (l *serialLidar) Images(context.Context, []string, map[string]interface{}) ([]camera.NamedImage, resource.ResponseMetadata, error) {
	return nil, resource.ResponseMetadata{}, errors.New("lidar has no image; use GetPointCloud")
}

func (l *serialLidar) Properties(context.Context) (camera.Properties, error) {
	return camera.Properties{SupportsPCD: true}, nil
}

func (l *serialLidar) Geometries(context.Context, map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil
}

func (l *serialLidar) Close(context.Context) error {
	var err error
	l.closeOnce.Do(func() {
		l.port.Write(ydStopScan) // best effort: spins the motor down on a YDLIDAR that listens
		err = l.port.Close()
		<-l.done
	})
	return err
}

// get_laser_scan, for nav-stack: one revolution as a ROS-style LaserScan in the lidar frame.
const (
	scanBins = 720 // 0.5°: finer than either lidar's ~0.8–0.9° spacing
	// Fixed, not the component name: nav-stack treats a frame containing "front"/"back" and
	// "laser" as a MiR250 laser with a hard-coded mount.
	scanFrameID = "mentorpi_lidar"
)

func (l *serialLidar) DoCommand(_ context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if cmd["command"] != "get_laser_scan" {
		return nil, fmt.Errorf("unknown command %v (supported: get_laser_scan)", cmd["command"])
	}
	r, err := l.latest()
	if err != nil {
		return nil, err
	}
	return map[string]interface{}{"scans": []interface{}{map[string]interface{}{
		"topic":   "scan",
		"age_s":   time.Since(r.at).Seconds(),
		"message": laserScan(r.points),
	}}}, nil
}

// laserScan bins returns by counter-clockwise angle from −π (the frame's −X axis), in metres;
// 0 means no return, and the nearest return wins a bin.
func laserScan(pts []ldPoint) map[string]interface{} {
	inc := 2 * math.Pi / scanBins
	ranges := make([]float64, scanBins)
	for _, p := range pts {
		th := math.Remainder(-p.angle*math.Pi/180, 2*math.Pi) // clockwise → CCW, in [−π, π]
		i := int(math.Round((th+math.Pi)/inc)) % scanBins
		if d := float64(p.distMM) / 1000; ranges[i] == 0 || d < ranges[i] {
			ranges[i] = d
		}
	}
	out := make([]interface{}, scanBins)
	for i, d := range ranges {
		out[i] = d
	}
	return map[string]interface{}{
		"header":          map[string]interface{}{"frame_id": scanFrameID},
		"angle_min":       -math.Pi,
		"angle_max":       math.Pi - inc,
		"angle_increment": inc,
		"range_min":       0.02,
		"range_max":       16.0, // both are rated to 12 m; the T-mini returned 13 m on the bench
		"ranges":          out,
	}
}
