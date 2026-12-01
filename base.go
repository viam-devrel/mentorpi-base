package main

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var (
	family    = resource.NewModelFamily("devrel", "mentorpi")
	BaseModel = family.WithModel("base")

	errSpinInPlace = errors.New("ackermann drive cannot spin in place; use SetVelocity with nonzero linear")
	errLateral     = errors.New("ackermann drive cannot move sideways; linear.X must be 0")
)

const (
	steerServoID = 3
	resendEvery  = 100 * time.Millisecond
	// Off: viam-server already stops the base ~2 s after the commanding client's session lapses,
	// and the app's base controls send one command per keypress, which a watchdog cuts short.
	defaultWatchdogMS = 0
	// The bench A1 drove backwards with Hiwonder's motor signs (ackermann.py), so its rear motors
	// are wired the other way round.
	ackermannDriveSign = -1.0
)

func init() {
	resource.RegisterComponent(base.API, BaseModel, resource.Registration[base.Base, *BaseConfig]{
		Constructor: func(_ context.Context, _ resource.Dependencies, conf resource.Config, logger logging.Logger) (base.Base, error) {
			cfg, err := resource.NativeConfig[*BaseConfig](conf)
			if err != nil {
				return nil, err
			}
			return newMentorBase(conf.ResourceName(), *cfg, logger)
		},
	})
}

type BaseConfig struct {
	Drive          string  `json:"drive"`
	SerialPath     string  `json:"serial_path,omitempty"`
	WheelbaseM     float64 `json:"wheelbase_m,omitempty"`
	TrackM         float64 `json:"track_m,omitempty"`
	WheelDiameterM float64 `json:"wheel_diameter_m,omitempty"`
	LinearScale    float64 `json:"linear_scale,omitempty"`
	AngularScale   float64 `json:"angular_scale,omitempty"`
	MaxLinearMPS   float64 `json:"max_linear_mps,omitempty"`
	MaxAngularRadS float64 `json:"max_angular_rads,omitempty"`
	WatchdogMS     *int    `json:"watchdog_ms,omitempty"`   // nil or 0 disables
	MaxSteerDeg    float64 `json:"max_steer_deg,omitempty"` // ackermann; 0 → 29 (2024 A1); 2025 A1 allows up to 40
}

func (c *BaseConfig) Validate(path string) ([]string, []string, error) {
	if _, ok := defaultGeometry[c.Drive]; !ok {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf(`drive must be "mecanum" or "ackermann", got %q`, c.Drive))
	}
	if c.WatchdogMS != nil && *c.WatchdogMS != 0 && *c.WatchdogMS < 200 {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("watchdog_ms must be 0 (off) or >= 200, got %d", *c.WatchdogMS))
	}
	if c.MaxSteerDeg > maxSteerLimitDeg {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("max_steer_deg must be <= %d, got %v", maxSteerLimitDeg, c.MaxSteerDeg))
	}
	for name, v := range map[string]float64{
		"wheelbase_m": c.WheelbaseM, "track_m": c.TrackM, "wheel_diameter_m": c.WheelDiameterM,
		"linear_scale": c.LinearScale, "angular_scale": c.AngularScale,
		"max_linear_mps": c.MaxLinearMPS, "max_angular_rads": c.MaxAngularRadS, "max_steer_deg": c.MaxSteerDeg,
	} {
		if v < 0 {
			return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("%s must be >= 0 (0 = default), got %v", name, v))
		}
	}
	return nil, nil, nil
}

func or(v, def float64) float64 {
	if v == 0 {
		return def
	}
	return v
}

type mentorBase struct {
	resource.Named
	logger                             logging.Logger
	drive                              string
	geo                                geometry
	linScale, angScale, maxLin, maxAng float64
	conn                               *conn

	mu         sync.Mutex
	lastCmd    time.Time
	moving     bool
	cancelMove context.CancelFunc // non-nil while MoveStraight/Spin runs
	moveID     uint64             // identifies the current MoveStraight/Spin

	closed    chan struct{}
	wg        sync.WaitGroup
	closeOnce sync.Once
}

func newMentorBase(name resource.Name, cfg BaseConfig, logger logging.Logger) (*mentorBase, error) {
	g := defaultGeometry[cfg.Drive]
	path := cfg.SerialPath
	if path == "" {
		path = defaultBoardPath
	}
	c, err := acquire(path)
	if err != nil {
		return nil, err
	}
	if cfg.Drive == "ackermann" {
		if err := c.claimPWM(steerServoID, name.ShortName()); err != nil {
			c.release()
			return nil, err
		}
	}
	b := &mentorBase{
		Named:  name.AsNamed(),
		logger: logger,
		drive:  cfg.Drive,
		geo: geometry{
			wheelbase:     or(cfg.WheelbaseM, g.wheelbase),
			track:         or(cfg.TrackM, g.track),
			wheelDiameter: or(cfg.WheelDiameterM, g.wheelDiameter),
			maxSteer:      or(cfg.MaxSteerDeg*math.Pi/180, g.maxSteer),
		},
		linScale: or(cfg.LinearScale, 1),
		angScale: or(cfg.AngularScale, 1),
		maxLin:   or(cfg.MaxLinearMPS, 0.2),
		maxAng:   or(cfg.MaxAngularRadS, 0.5),
		conn:     c,
		closed:   make(chan struct{}),
	}
	// Known state at start, like Hiwonder's node.
	if err := b.Stop(context.Background(), nil); err != nil {
		b.releaseConn()
		return nil, err
	}
	wd := defaultWatchdogMS
	if cfg.WatchdogMS != nil {
		wd = *cfg.WatchdogMS
	}
	if wd > 0 {
		b.wg.Add(1)
		go b.watchdog(time.Duration(wd) * time.Millisecond)
	}
	return b, nil
}

// sendLocked writes motor (and, on ackermann, steering) frames for a body velocity:
// vx forward, vy left (m/s), w CCW (rad/s). Scales are applied here. Caller holds b.mu.
func (b *mentorBase) sendLocked(vx, vy, w float64) error {
	reqVx, reqVy, reqW := vx, vy, w
	vx, vy, w = vx*b.linScale, vy*b.linScale, w*b.angScale
	stopping := vx == 0 && vy == 0 && w == 0
	// A stop must reach the wire even after a read error; conn.write refuses then.
	wr := b.conn.write
	if stopping {
		wr = b.conn.writeRaw
	}
	var err error
	if b.drive == "mecanum" {
		err = wr(funcMotor, motorPayload(mecanumRPS(b.geo, vx, vy, w)))
	} else {
		rps, pulse := ackermannRPS(b.geo, vx, w)
		for i := range rps {
			rps[i] *= ackermannDriveSign
		}
		err = errors.Join(
			wr(funcMotor, motorPayload(rps)),
			wr(funcPWMServo, servoPayload(steerServoID, benchSteer(pulse), servoDurationMs)),
		)
	}
	if err == nil {
		b.lastCmd = time.Now()
		b.moving = !stopping
		b.conn.setCmd(reqVx, reqVy, reqW)
	}
	return err
}

func (b *mentorBase) cancelMoveLocked() {
	if b.cancelMove != nil {
		b.cancelMove()
		b.cancelMove = nil
	}
}

func (b *mentorBase) check(vx, vy, w float64) error {
	if b.drive != "ackermann" {
		return nil
	}
	if vy != 0 {
		return errLateral
	}
	if vx == 0 && w != 0 {
		return errSpinInPlace
	}
	return nil
}

// SetVelocity: linear mm/s (+Y forward, +X right), angular deg/s (+Z CCW).
func (b *mentorBase) SetVelocity(_ context.Context, linear, angular r3.Vector, _ map[string]interface{}) error {
	if err := finite(linear.X, linear.Y, linear.Z, angular.X, angular.Y, angular.Z); err != nil {
		return err
	}
	vx, vy, w := linear.Y/1000, -linear.X/1000, angular.Z*math.Pi/180
	if err := b.check(vx, vy, w); err != nil {
		return err
	}
	b.mu.Lock()
	defer b.mu.Unlock()
	b.cancelMoveLocked()
	return b.sendLocked(vx, vy, w)
}

func finite(vs ...float64) error {
	for _, v := range vs {
		if math.IsNaN(v) || math.IsInf(v, 0) {
			return errors.New("non-finite value in base command")
		}
	}
	return nil
}

func clamp1(v float64) float64 { return math.Max(-1, math.Min(1, v)) }

// SetPower: fractions of max_linear_mps / max_angular_rads. On ackermann, angular alone steers without driving.
func (b *mentorBase) SetPower(_ context.Context, linear, angular r3.Vector, _ map[string]interface{}) error {
	if err := finite(linear.X, linear.Y, linear.Z, angular.X, angular.Y, angular.Z); err != nil {
		return err
	}
	vx, vy, w := clamp1(linear.Y)*b.maxLin, -clamp1(linear.X)*b.maxLin, clamp1(angular.Z)*b.maxAng
	b.mu.Lock()
	defer b.mu.Unlock()
	if b.drive == "ackermann" && vx == 0 && vy == 0 && w != 0 {
		b.cancelMoveLocked()
		b.lastCmd, b.moving = time.Now(), false
		err := errors.Join(
			b.conn.writeRaw(funcMotor, motorPayload([4]float64{})),
			b.conn.write(funcPWMServo, servoPayload(steerServoID, benchSteer(steerPulse(clamp1(angular.Z)*b.geo.maxSteer)), servoDurationMs)),
		)
		if err == nil {
			b.conn.setCmd(0, 0, 0)
		}
		return err
	}
	if err := b.check(vx, vy, w); err != nil {
		return err
	}
	b.cancelMoveLocked()
	return b.sendLocked(vx, vy, w)
}

func sign(v float64) float64 { return math.Copysign(1, v) }

// MoveStraight is open-loop: hold the velocity for |distance/speed|, then stop.
func (b *mentorBase) MoveStraight(ctx context.Context, distanceMm int, mmPerSec float64, _ map[string]interface{}) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	if err := finite(mmPerSec); err != nil {
		return err
	}
	if distanceMm == 0 || mmPerSec == 0 {
		return b.Stop(ctx, nil)
	}
	d := float64(distanceMm)
	v := sign(d) * sign(mmPerSec) * math.Abs(mmPerSec) / 1000
	return b.runMove(ctx, time.Duration(math.Abs(d/mmPerSec)*float64(time.Second)), v, 0, 0)
}

// Spin is open-loop: hold the turn rate for |angle/rate|, then stop. Not supported on ackermann.
func (b *mentorBase) Spin(ctx context.Context, angleDeg, degsPerSec float64, _ map[string]interface{}) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	if b.drive == "ackermann" {
		return errSpinInPlace
	}
	if err := finite(angleDeg, degsPerSec); err != nil {
		return err
	}
	if angleDeg == 0 || degsPerSec == 0 {
		return b.Stop(ctx, nil)
	}
	w := sign(angleDeg) * sign(degsPerSec) * math.Abs(degsPerSec) * math.Pi / 180
	return b.runMove(ctx, time.Duration(math.Abs(angleDeg/degsPerSec)*float64(time.Second)), 0, 0, w)
}

// runMove holds a velocity for dur, re-sending every resendEvery so the watchdog stays fed.
// A newer command or Stop supersedes it (returns nil, motors left to the newer command);
// a cancelled caller ctx stops the motors and returns ctx.Err().
func (b *mentorBase) runMove(parent context.Context, dur time.Duration, vx, vy, w float64) error {
	ctx, cancel := context.WithCancel(parent)
	defer cancel()
	b.mu.Lock()
	b.cancelMoveLocked()
	b.cancelMove = cancel
	b.moveID++
	mine := b.moveID
	err := b.sendLocked(vx, vy, w)
	b.mu.Unlock()
	if err != nil {
		return errors.Join(err, b.Stop(context.Background(), nil))
	}

	timer := time.NewTimer(dur)
	defer timer.Stop()
	tick := time.NewTicker(resendEvery)
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			if parent.Err() == nil {
				b.mu.Lock()
				b.mu.Unlock() // the superseder cancels and writes under b.mu; wait for it to finish
				return nil    // superseded
			}
			// Only stop if no newer command has taken over since we started.
			b.mu.Lock()
			defer b.mu.Unlock()
			if b.cancelMove != nil && b.moveID == mine {
				b.cancelMoveLocked()
				return errors.Join(parent.Err(), b.sendLocked(0, 0, 0))
			}
			return parent.Err()
		case <-timer.C:
			b.mu.Lock()
			defer b.mu.Unlock()
			if ctx.Err() != nil {
				return nil // superseded at the last moment
			}
			b.cancelMove = nil
			return b.sendLocked(0, 0, 0)
		case <-tick.C:
			b.mu.Lock()
			if ctx.Err() == nil {
				err = b.sendLocked(vx, vy, w)
			}
			b.mu.Unlock()
			if err != nil {
				return errors.Join(err, b.Stop(context.Background(), nil))
			}
		}
	}
}

func (b *mentorBase) Stop(_ context.Context, _ map[string]interface{}) error {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.cancelMoveLocked()
	return b.sendLocked(0, 0, 0) // ackermann: also centers the servo
}

func (b *mentorBase) IsMoving(context.Context) (bool, error) {
	b.mu.Lock()
	defer b.mu.Unlock()
	return b.moving, nil
}

func (b *mentorBase) watchdog(timeout time.Duration) {
	defer b.wg.Done()
	t := time.NewTicker(timeout / 4)
	defer t.Stop()
	for {
		select {
		case <-b.closed:
			return
		case <-t.C:
			b.mu.Lock()
			if b.moving && time.Since(b.lastCmd) > timeout {
				b.cancelMoveLocked()
				if err := b.sendLocked(0, 0, 0); err != nil {
					b.logger.Errorw("watchdog stop failed", "error", err)
				} else {
					b.logger.Warnf("no base command for %s; motors stopped", timeout)
				}
			}
			b.mu.Unlock()
		}
	}
}

func (b *mentorBase) Properties(context.Context, map[string]interface{}) (base.Properties, error) {
	p := base.Properties{WidthMeters: b.geo.track, WheelCircumferenceMeters: math.Pi * b.geo.wheelDiameter}
	if b.drive == "ackermann" {
		p.TurningRadiusMeters = b.geo.wheelbase / math.Tan(b.geo.maxSteer)
	}
	return p, nil
}

func (b *mentorBase) Geometries(context.Context, map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil // set geometry in the component's frame config
}

func (b *mentorBase) Close(ctx context.Context) error {
	var err error
	b.closeOnce.Do(func() {
		close(b.closed)
		b.wg.Wait()
		err = errors.Join(b.Stop(ctx, nil), b.releaseConn())
	})
	return err
}

// benchSteer mirrors Hiwonder's steering pulse about centre: on the bench A1, their sign steered
// right for a left command (left is above 1500 µs).
func benchSteer(pulse float64) uint16 { return uint16(math.Round(3000 - pulse)) }

// releaseConn frees the steering channel (if claimed) and drops the conn reference.
func (b *mentorBase) releaseConn() error {
	if b.drive == "ackermann" {
		b.conn.freePWM(steerServoID, b.Name().ShortName())
	}
	return b.conn.release()
}
