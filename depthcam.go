package main

import (
	"bytes"
	"context"
	"errors"
	"fmt"
	"image/color"
	"image/jpeg"
	"sync"
	"sync/atomic"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/data"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/rimage"
	"go.viam.com/rdk/rimage/transform"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/utils"
)

var DepthCameraModel = family.WithModel("depth_camera")

// Package-level so tests can swap them.
var (
	openFrameSourceFn   = openFrameSource
	depthFirstFrameWait = 2 * time.Second
	depthStaleAfter     = time.Second
	depthPollTimeout    = 200 * time.Millisecond
)

type depthCameraConfig struct {
	VideoPath string `json:"video_path,omitempty"`
	resource.TriviallyValidateConfig
}

func init() {
	resource.RegisterComponent(camera.API, DepthCameraModel, resource.Registration[camera.Camera, *depthCameraConfig]{
		Constructor: func(ctx context.Context, _ resource.Dependencies, conf resource.Config, logger logging.Logger) (camera.Camera, error) {
			cfg, err := resource.NativeConfig[*depthCameraConfig](conf)
			if err != nil {
				return nil, err
			}
			return newDepthCamera(ctx, conf.ResourceName(), *cfg, logger)
		},
	})
}

type depthFrame struct {
	f  hp60cFrame
	at time.Time
}

type depthCamera struct {
	resource.Named
	logger     logging.Logger
	path       string
	src        frameSource
	calib      hpCalib // from the first valid frame; constant per unit
	latest     atomic.Pointer[depthFrame]
	readErr    atomic.Pointer[error]
	lastReject atomic.Pointer[error] // why the last frame was rejected, for the startup timeout error
	first      chan struct{}
	firstOnce  sync.Once
	stop       chan struct{}
	done       chan struct{}
	closeOnce  sync.Once
	closeErr   error
}

var _ camera.Camera = (*depthCamera)(nil)

func newDepthCamera(ctx context.Context, name resource.Name, cfg depthCameraConfig, logger logging.Logger) (*depthCamera, error) {
	src, path, err := openFrameSourceFn(cfg.VideoPath)
	if err != nil {
		return nil, err
	}
	c := &depthCamera{
		Named: name.AsNamed(), logger: logger, path: path, src: src,
		first: make(chan struct{}), stop: make(chan struct{}), done: make(chan struct{}),
	}
	go c.readLoop()
	timer := time.NewTimer(depthFirstFrameWait)
	defer timer.Stop()
	select {
	case <-c.first:
		c.calib = c.latest.Load().f.calib
		return c, nil
	case <-c.done: // the reader hit a fatal error before any valid frame
		err = *c.readErr.Load()
	case <-timer.C:
		err = fmt.Errorf("no valid frame from the depth camera %s within %s", path, depthFirstFrameWait)
		if r := c.lastReject.Load(); r != nil {
			err = fmt.Errorf("%w; last frame rejected: %v", err, *r)
		}
	case <-ctx.Done():
		err = ctx.Err()
	}
	return nil, errors.Join(err, c.Close(context.Background()))
}

// readLoop is the only code that touches the source's buffers; Close waits for it to exit.
func (c *depthCamera) readLoop() {
	defer close(c.done)
	rejected := 0
	for {
		select {
		case <-c.stop:
			return
		default:
		}
		buf, ok, err := c.src.Next(depthPollTimeout)
		if err != nil {
			e := fmt.Errorf("depth camera %s: %w (restart the module to reconnect)", c.path, err)
			c.readErr.Store(&e)
			return
		}
		if !ok {
			continue
		}
		f, err := parseHP60C(buf)
		if err != nil {
			rejected++
			c.lastReject.Store(&err)
			if rejected == 1 || rejected%100 == 0 {
				c.logger.Debugw("skipping invalid depth camera frame", "error", err, "rejected", rejected)
			}
			continue
		}
		c.latest.Store(&depthFrame{f: f, at: time.Now()})
		c.firstOnce.Do(func() { close(c.first) })
	}
}

func (c *depthCamera) frame() (*depthFrame, error) {
	if p := c.readErr.Load(); p != nil {
		return nil, *p
	}
	f := c.latest.Load()
	if f == nil {
		return nil, errors.New("no frame from the depth camera yet")
	}
	if age := time.Since(f.at); age > depthStaleAfter {
		return nil, fmt.Errorf("depth camera frame is stale (%s old)", age.Round(time.Millisecond))
	}
	return f, nil
}

func (c *depthCamera) Images(_ context.Context, filter []string, _ map[string]interface{}) ([]camera.NamedImage, resource.ResponseMetadata, error) {
	wantColor, wantDepth := len(filter) == 0, len(filter) == 0
	for _, s := range filter {
		switch s {
		case "color":
			wantColor = true
		case "depth":
			wantDepth = true
		default:
			return nil, resource.ResponseMetadata{}, fmt.Errorf("unknown source %q (have \"color\", \"depth\")", s)
		}
	}
	f, err := c.frame()
	if err != nil {
		return nil, resource.ResponseMetadata{}, err
	}
	var out []camera.NamedImage
	if wantColor {
		img, err := jpeg.Decode(bytes.NewReader(f.f.jpeg))
		if err != nil {
			return nil, resource.ResponseMetadata{}, fmt.Errorf("decode colour: %w", err)
		}
		var buf bytes.Buffer
		if err := jpeg.Encode(&buf, flipVertical(img), &jpeg.Options{Quality: 90}); err != nil {
			return nil, resource.ResponseMetadata{}, fmt.Errorf("encode colour: %w", err)
		}
		ni, err := camera.NamedImageFromBytes(buf.Bytes(), "color", utils.MimeTypeJPEG, data.Annotations{})
		if err != nil {
			return nil, resource.ResponseMetadata{}, err
		}
		out = append(out, ni)
	}
	if wantDepth {
		reg, _ := register(depthMM(f.f.depthRaw), f.f.calib, false)
		dm := rimage.NewEmptyDepthMap(hpWidth, hpHeight)
		for i, v := range reg { // flipped top to bottom, like the colour image
			dm.Set(i%hpWidth, hpHeight-1-i/hpWidth, rimage.Depth(v))
		}
		ni, err := camera.NamedImageFromImage(dm, "depth", utils.MimeTypeRawDepth, data.Annotations{})
		if err != nil {
			return nil, resource.ResponseMetadata{}, err
		}
		out = append(out, ni)
	}
	return out, resource.ResponseMetadata{CapturedAt: f.at}, nil
}

// NextPointCloud returns one point per depth sample, in mm in the colour optical frame
// (x right, y down, z forward), coloured from the JPEG. The sensor's y is negated to match the
// vertically flipped images.
func (c *depthCamera) NextPointCloud(context.Context, map[string]interface{}) (pointcloud.PointCloud, error) {
	f, err := c.frame()
	if err != nil {
		return nil, err
	}
	_, pts := register(depthMM(f.f.depthRaw), f.f.calib, true)
	img, err := jpeg.Decode(bytes.NewReader(f.f.jpeg))
	if err != nil {
		return nil, fmt.Errorf("decode colour: %w", err)
	}
	pc := pointcloud.NewBasicPointCloud(len(pts))
	for _, p := range pts {
		r, g, b, _ := img.At(p.u, p.v).RGBA()
		col := color.NRGBA{R: uint8(r >> 8), G: uint8(g >> 8), B: uint8(b >> 8), A: 255}
		if err := pc.Set(r3.Vector{X: p.x, Y: -p.y, Z: p.z}, pointcloud.NewColoredData(col)); err != nil {
			return nil, err
		}
	}
	return pc, nil
}

func (c *depthCamera) Properties(context.Context) (camera.Properties, error) {
	k := c.calib.color
	return camera.Properties{
		SupportsPCD: true,
		ImageType:   camera.ColorStream,
		IntrinsicParams: &transform.PinholeCameraIntrinsics{
			Width: hpWidth, Height: hpHeight, Fx: k.fx, Fy: k.fy,
			Ppx: k.cx, Ppy: hpHeight - 1 - k.cy, // principal point of the flipped image
		},
		MimeTypes: []string{utils.MimeTypeJPEG, utils.MimeTypeRawDepth},
	}, nil
}

func (c *depthCamera) Geometries(context.Context, map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil
}

// Close stops the reader and waits for it before the source unmaps its buffers.
func (c *depthCamera) Close(context.Context) error {
	c.closeOnce.Do(func() {
		close(c.stop)
		<-c.done
		closed := errors.New("depth camera is closed")
		c.readErr.CompareAndSwap(nil, &closed) // keep an earlier fatal error as the cause
		c.closeErr = c.src.Close()
	})
	return c.closeErr
}
