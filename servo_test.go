package main

import (
	"context"
	"encoding/binary"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/servo"
	"go.viam.com/rdk/logging"
)

func newTestServo(t *testing.T, cfg servoConfig) (*mentorServo, *fakePort) {
	t.Helper()
	stats := useFakePorts(t)
	s, err := newServo(servo.Named("s"), cfg)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { s.Close(context.Background()) })
	_, port := stats()
	return s, port
}

// servoFrames returns (channel, pulse µs, duration ms) for every PWM servo frame written.
func servoFrames(p *fakePort) [][3]uint16 {
	var out [][3]uint16
	for _, f := range p.written() {
		if f.fn == funcPWMServo {
			d := f.data
			out = append(out, [3]uint16{uint16(d[4]), binary.LittleEndian.Uint16(d[5:]), binary.LittleEndian.Uint16(d[1:])})
		}
	}
	return out
}

func TestServoValidate(t *testing.T) {
	bad := []servoConfig{
		{},
		{Channel: 5},
		{Channel: 1, MinAngleDeg: fp(100), MaxAngleDeg: fp(90)},
		{Channel: 1, MinAngleDeg: fp(-1)},
		{Channel: 1, MaxAngleDeg: fp(181)},
	}
	for _, c := range bad {
		if _, _, err := c.Validate("p"); err == nil {
			t.Errorf("%+v: want error", c)
		}
	}
	if _, _, err := (&servoConfig{Channel: 4, MinAngleDeg: fp(45), MaxAngleDeg: fp(135)}).Validate("p"); err != nil {
		t.Error(err)
	}
}

func TestServoMovePulses(t *testing.T) {
	s, port := newTestServo(t, servoConfig{Channel: 2})
	if n := len(servoFrames(port)); n != 0 {
		t.Fatalf("construct wrote %d servo frames, want 0", n)
	}
	ctx := context.Background()
	for _, c := range []struct {
		deg   uint32
		pulse uint16
	}{{0, 500}, {90, 1500}, {180, 2500}, {45, 1000}} {
		if err := s.Move(ctx, c.deg, nil); err != nil {
			t.Fatal(err)
		}
		fs := servoFrames(port)
		if got := fs[len(fs)-1]; got != [3]uint16{2, c.pulse, servoMoveMs} {
			t.Errorf("Move(%d): frame %v, want channel 2, %d µs, %d ms", c.deg, got, c.pulse, servoMoveMs)
		}
		if p, _ := s.Position(ctx, nil); p != c.deg {
			t.Errorf("Position after Move(%d) = %d", c.deg, p)
		}
	}
}

func TestServoInvertAndLimits(t *testing.T) {
	s, port := newTestServo(t, servoConfig{Channel: 1, MinAngleDeg: fp(45), MaxAngleDeg: fp(135), Invert: true})
	ctx := context.Background()
	if err := s.Move(ctx, 60, nil); err != nil {
		t.Fatal(err)
	}
	if got := servoFrames(port)[0][1]; got != 1833 { // 180−60 = 120° → 500 + 120·2000/180
		t.Errorf("inverted pulse %d, want 1833", got)
	}
	if p, _ := s.Position(ctx, nil); p != 60 {
		t.Errorf("Position %d, want the commanded 60", p)
	}
	for _, deg := range []uint32{44, 136} {
		if err := s.Move(ctx, deg, nil); err == nil || !strings.Contains(err.Error(), "45–135") {
			t.Errorf("Move(%d): err %v, want range error", deg, err)
		}
	}
	if n := len(servoFrames(port)); n != 1 {
		t.Errorf("%d frames, want out-of-range moves to write nothing", n)
	}
}

func TestServoMoveBlocksThenIdle(t *testing.T) {
	s, _ := newTestServo(t, servoConfig{Channel: 1})
	ctx := context.Background()
	start := time.Now()
	done := make(chan struct{})
	go func() { s.Move(ctx, 90, nil); close(done) }()
	eventually(t, func() bool { m, _ := s.IsMoving(ctx); return m })
	<-done
	if el := time.Since(start); el < servoMoveMs*time.Millisecond {
		t.Errorf("Move returned after %s, want ≥ %d ms", el, servoMoveMs)
	}
	if m, _ := s.IsMoving(ctx); m {
		t.Error("still moving after Move returned")
	}
	cctx, cancel := context.WithCancel(ctx)
	cancel()
	if err := s.Move(cctx, 10, nil); err == nil {
		t.Error("Move with a cancelled context: want error")
	}
}

func TestServoChannelClaims(t *testing.T) {
	useFakePorts(t)
	ctx := context.Background()
	a, err := newServo(servo.Named("pan"), servoConfig{Channel: 1})
	if err != nil {
		t.Fatal(err)
	}
	if _, err := newServo(servo.Named("dup"), servoConfig{Channel: 1}); err == nil || !strings.Contains(err.Error(), "pan") {
		t.Fatalf("duplicate channel: err %v, want one naming pan", err)
	}
	a.Close(ctx)
	b, err := newServo(servo.Named("again"), servoConfig{Channel: 1})
	if err != nil {
		t.Fatalf("channel not freed on Close: %v", err)
	}
	defer b.Close(ctx)

	acker, err := newMentorBase(base.Named("acker"), BaseConfig{Drive: "ackermann", WatchdogMS: intp(0)}, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	if _, err := newServo(servo.Named("steer"), servoConfig{Channel: 3}); err == nil || !strings.Contains(err.Error(), "acker") {
		t.Errorf("servo on the steering channel: err %v, want one naming acker", err)
	}
	acker.Close(ctx)
	s3, err := newServo(servo.Named("steer"), servoConfig{Channel: 3})
	if err != nil {
		t.Fatalf("channel 3 not freed by the base's Close: %v", err)
	}
	defer s3.Close(ctx)
	if _, err := newMentorBase(base.Named("acker2"), BaseConfig{Drive: "ackermann", WatchdogMS: intp(0)}, logging.NewTestLogger(t)); err == nil {
		t.Error("ackermann base with channel 3 taken: want error")
	}
	mec, err := newMentorBase(base.Named("mec"), BaseConfig{Drive: "mecanum", WatchdogMS: intp(0)}, logging.NewTestLogger(t))
	if err != nil {
		t.Fatalf("mecanum base doesn't use channel 3: %v", err)
	}
	mec.Close(ctx)
}

func fp(v float64) *float64 { return &v }
