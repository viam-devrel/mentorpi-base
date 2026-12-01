package main

import (
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"path/filepath"
	"sync"
	"sync/atomic"
	"time"

	"go.bug.st/serial"
)

// Package-level so tests can swap them.
var (
	openPort    = openSerial
	settleDelay = 500 * time.Millisecond // Hiwonder's SDK sleeps 0.5 s after open
	staleAfter  = time.Second
)

func openSerial(path string) (io.ReadWriteCloser, error) {
	return serial.Open(path, &serial.Mode{
		BaudRate:          1_000_000,
		InitialStatusBits: &serial.ModemOutputBits{RTS: false, DTR: false},
	})
}

type sample[T any] struct {
	v  T
	at time.Time
}

// bodyVel is the base's last requested body velocity: vx forward, vy left (m/s), w CCW (rad/s),
// before linear_scale/angular_scale. zeroSince is when it last became zero; zero time while moving.
type bodyVel struct {
	vx, vy, w float64
	zeroSince time.Time
}

func (v bodyVel) isZero() bool { return v.vx == 0 && v.vy == 0 && v.w == 0 }

// conn is one open board link shared by every model in the process.
type conn struct {
	path string
	port io.ReadWriteCloser
	refs int // guarded by registryMu
	done chan struct{}

	opened time.Time               // when the port was opened; zeroSince before any command
	cmd    atomic.Pointer[bodyVel] // last requested body velocity; nil = zero since opened

	wmu sync.Mutex // serializes frames on the wire

	pwmMu sync.Mutex
	pwm   map[byte]string // PWM servo channel → owning resource

	imu     atomic.Pointer[sample[[6]float32]] // ax, ay, az (g), gx, gy, gz (deg/s)
	battery atomic.Pointer[sample[uint16]]     // raw SYS 04 value (assumed mV)
	readErr atomic.Pointer[error]
	yawInt  yawIntegrator            // read loop only
	yaw     atomic.Pointer[yawState] // published after every IMU frame
}

var (
	registryMu sync.Mutex
	registry   = map[string]*conn{}
)

// acquire returns the shared conn for path, opening it on first use. registryMu is held for the
// whole open, so concurrent constructors wait and then share one conn; the port never opens twice.
func acquire(path string) (*conn, error) {
	// Key on the real device so /dev/rrc and the /dev/ttyACM0 it points at share one conn.
	if real, err := filepath.EvalSymlinks(path); err == nil {
		path = real
	}
	registryMu.Lock()
	defer registryMu.Unlock()
	if c, ok := registry[path]; ok {
		c.refs++
		return c, nil
	}
	port, err := openPort(path)
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", path, err)
	}
	time.Sleep(settleDelay)
	c := &conn{path: path, port: port, refs: 1, done: make(chan struct{}), opened: time.Now()}
	go c.readLoop()
	registry[path] = c
	return c, nil
}

// release drops one reference. The last one stops the motors and closes the port.
func (c *conn) release() error {
	registryMu.Lock()
	defer registryMu.Unlock()
	if c.refs <= 0 {
		return nil // already fully released
	}
	c.refs--
	if c.refs > 0 {
		return nil
	}
	if registry[c.path] == c {
		delete(registry, c.path)
	}
	// writeRaw, not write: still try to stop the motors after a read error.
	stopErr := c.writeRaw(funcMotor, motorPayload([4]float64{}))
	c.setCmd(0, 0, 0)
	closeErr := c.port.Close()
	<-c.done
	return errors.Join(stopErr, closeErr)
}

// setCmd records a requested body velocity. zeroSince only moves on a nonzero→zero transition,
// so repeated zero commands (nav-stack parks by resending them) don't restart the stationary clock.
// ponytail: load-then-store isn't atomic across writers; only one base drives a conn.
func (c *conn) setCmd(vx, vy, w float64) {
	next := bodyVel{vx: vx, vy: vy, w: w}
	if next.isZero() {
		if prev := c.command(); prev.isZero() {
			next.zeroSince = prev.zeroSince
		} else {
			next.zeroSince = time.Now()
		}
	}
	c.cmd.Store(&next)
}

// command returns the last requested velocity; before any, zero since the port opened.
func (c *conn) command() bodyVel {
	if p := c.cmd.Load(); p != nil {
		return *p
	}
	return bodyVel{zeroSince: c.opened}
}

func (c *conn) err() error {
	if p := c.readErr.Load(); p != nil {
		return *p
	}
	return nil
}

func (c *conn) write(fn byte, data []byte) error {
	if err := c.err(); err != nil {
		return err
	}
	return c.writeRaw(fn, data)
}

func (c *conn) writeRaw(fn byte, data []byte) error {
	c.wmu.Lock()
	defer c.wmu.Unlock()
	_, err := c.port.Write(encode(fn, data))
	return err
}

func (c *conn) readLoop() {
	defer close(c.done)
	var d decoder
	buf := make([]byte, 256)
	for {
		n, err := c.port.Read(buf)
		for _, b := range buf[:n] {
			if f, ok := d.feed(b); ok {
				c.handle(f)
			}
		}
		if err != nil {
			e := fmt.Errorf("serial %s: %w (restart the module to reconnect)", c.path, err)
			c.readErr.Store(&e)
			return
		}
	}
}

func (c *conn) handle(f frame) {
	now := time.Now()
	switch {
	case f.fn == funcIMU && len(f.data) == 24:
		s := sample[[6]float32]{at: now}
		for i := range s.v {
			s.v[i] = math.Float32frombits(binary.LittleEndian.Uint32(f.data[i*4:]))
		}
		c.imu.Store(&s)
		y := c.yawInt.step(float64(s.v[5]), c.command(), now)
		c.yaw.Store(&y)
	case f.fn == funcSys && len(f.data) == 3 && f.data[0] == 0x04:
		c.battery.Store(&sample[uint16]{v: binary.LittleEndian.Uint16(f.data[1:]), at: now})
	}
	// KEY, GAMEPAD, SBUS, servo replies: dropped until a later spec needs them.
}

// fresh returns the latest value in slot, or an error if the link is dead, nothing has
// arrived, or the newest value is older than staleAfter. Never a zero value posing as data.
func fresh[T any](c *conn, slot *atomic.Pointer[sample[T]], what string) (T, error) {
	var zero T
	if err := c.err(); err != nil {
		return zero, err
	}
	s := slot.Load()
	if s == nil {
		return zero, fmt.Errorf("no %s data received from the MentorPi board yet", what)
	}
	if age := time.Since(s.at); age > staleAfter {
		return zero, fmt.Errorf("%s data is stale (%s old)", what, age.Round(time.Millisecond))
	}
	return s.v, nil
}

// claimPWM reserves a PWM servo channel for owner, so two components can't drive one servo.
func (c *conn) claimPWM(ch byte, owner string) error {
	c.pwmMu.Lock()
	defer c.pwmMu.Unlock()
	if prev, ok := c.pwm[ch]; ok {
		return fmt.Errorf("PWM servo channel %d is already used by %q", ch, prev)
	}
	if c.pwm == nil {
		c.pwm = map[byte]string{}
	}
	c.pwm[ch] = owner
	return nil
}

// freePWM releases ch if owner holds it; a no-op otherwise, so repeated Closes are safe.
func (c *conn) freePWM(ch byte, owner string) {
	c.pwmMu.Lock()
	defer c.pwmMu.Unlock()
	if c.pwm[ch] == owner {
		delete(c.pwm, ch)
	}
}
