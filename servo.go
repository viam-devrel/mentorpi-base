package main

import (
	"context"
	"fmt"
	"math"
	"sync"
	"time"

	"go.viam.com/rdk/components/servo"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
)

var ServoModel = family.WithModel("servo")

// servoMoveMs is how long the board takes to sweep to a new angle; Move blocks for it.
const servoMoveMs = 100

type servoConfig struct {
	SerialPath  string   `json:"serial_path,omitempty"`
	Channel     int      `json:"channel"`
	MinAngleDeg *float64 `json:"min_angle_deg,omitempty"`
	MaxAngleDeg *float64 `json:"max_angle_deg,omitempty"`
	Invert      bool     `json:"invert,omitempty"`
}

func (c *servoConfig) limits() (float64, float64) {
	lo, hi := 0.0, 180.0
	if c.MinAngleDeg != nil {
		lo = *c.MinAngleDeg
	}
	if c.MaxAngleDeg != nil {
		hi = *c.MaxAngleDeg
	}
	return lo, hi
}

func (c *servoConfig) Validate(path string) ([]string, []string, error) {
	if c.Channel < 1 || c.Channel > 4 {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("channel must be 1–4, got %d", c.Channel))
	}
	if lo, hi := c.limits(); lo < 0 || hi > 180 || lo >= hi {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("need 0 ≤ min_angle_deg < max_angle_deg ≤ 180, got %v–%v", lo, hi))
	}
	return nil, nil, nil
}

func init() {
	resource.RegisterComponent(servo.API, ServoModel, resource.Registration[servo.Servo, *servoConfig]{
		Constructor: func(_ context.Context, _ resource.Dependencies, conf resource.Config, _ logging.Logger) (servo.Servo, error) {
			cfg, err := resource.NativeConfig[*servoConfig](conf)
			if err != nil {
				return nil, err
			}
			return newServo(conf.ResourceName(), *cfg)
		},
	})
}

// mentorServo is a hobby servo on one of the board's PWM channels. It has no feedback, so
// Position is the last commanded angle.
type mentorServo struct {
	resource.Named
	sensorConn
	ch       byte
	lo, hi   float64
	invert   bool
	mu       sync.Mutex
	pos      uint32
	movingTo time.Time
}

func newServo(name resource.Name, cfg servoConfig) (*mentorServo, error) {
	path := serialConfig{SerialPath: cfg.SerialPath}.path()
	c, err := acquire(path)
	if err != nil {
		return nil, err
	}
	ch := byte(cfg.Channel)
	if err := c.claimPWM(ch, name.ShortName()); err != nil {
		c.release()
		return nil, err
	}
	lo, hi := cfg.limits()
	return &mentorServo{Named: name.AsNamed(), sensorConn: sensorConn{conn: c}, ch: ch, lo: lo, hi: hi, invert: cfg.Invert}, nil
}

// Move sends the servo to angleDeg and blocks while the board sweeps it there.
func (s *mentorServo) Move(ctx context.Context, angleDeg uint32, _ map[string]interface{}) error {
	a := float64(angleDeg)
	if a < s.lo || a > s.hi {
		return fmt.Errorf("angle %d° is outside this servo's %v–%v° range", angleDeg, s.lo, s.hi)
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	if s.invert {
		a = 180 - a
	}
	pulse := uint16(math.Round(500 + a*2000/180))
	if err := s.conn.write(funcPWMServo, servoPayload(s.ch, pulse, servoMoveMs)); err != nil {
		return err
	}
	until := time.Now().Add(servoMoveMs * time.Millisecond)
	s.mu.Lock()
	s.pos, s.movingTo = angleDeg, until
	s.mu.Unlock()
	select {
	case <-time.After(time.Until(until)):
		return nil
	case <-ctx.Done():
		return ctx.Err()
	}
}

func (s *mentorServo) Position(context.Context, map[string]interface{}) (uint32, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.pos, nil
}

func (s *mentorServo) IsMoving(context.Context) (bool, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return time.Now().Before(s.movingTo), nil
}

// Stop is a no-op: the board finishes its short sweep on its own.
func (s *mentorServo) Stop(context.Context, map[string]interface{}) error { return nil }

func (s *mentorServo) Close(ctx context.Context) error {
	s.conn.freePWM(s.ch, s.Name().ShortName())
	return s.sensorConn.Close(ctx)
}
