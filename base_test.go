package main

import (
	"context"
	"errors"
	"math"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/logging"
)

func intp(i int) *int { return &i }

func newTestBase(t *testing.T, cfg BaseConfig) (*mentorBase, *fakePort) {
	t.Helper()
	stats := useFakePorts(t)
	if cfg.WatchdogMS == nil {
		cfg.WatchdogMS = intp(0)
	}
	b, err := newMentorBase(base.Named("b"), cfg, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { b.Close(context.Background()) })
	_, port := stats()
	return b, port
}

func TestValidate(t *testing.T) {
	bad := []BaseConfig{
		{},
		{Drive: "tank"},
		{Drive: "mecanum", WatchdogMS: intp(100)},
		{Drive: "mecanum", LinearScale: -1},
		{Drive: "ackermann", MaxSteerDeg: 41}, // 2025 A1 hardware limit is 40°
		{Drive: "ackermann", MaxSteerDeg: -1},
	}
	for _, c := range bad {
		if _, _, err := c.Validate("p"); err == nil {
			t.Errorf("%+v: want error", c)
		}
	}
	for _, c := range []BaseConfig{{Drive: "mecanum"}, {Drive: "ackermann", WatchdogMS: intp(0)}, {Drive: "mecanum", WatchdogMS: intp(200)}, {Drive: "ackermann", MaxSteerDeg: 40}} {
		if _, _, err := c.Validate("p"); err != nil {
			t.Errorf("%+v: %v", c, err)
		}
	}
}

func TestMecanumSetVelocityWritesWheelSpeeds(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	// +Y forward 200 mm/s → every wheel at 0.2/(π·0.065) rev/s, left side negated.
	if err := b.SetVelocity(ctx, r3.Vector{Y: 200}, r3.Vector{}, nil); err != nil {
		t.Fatal(err)
	}
	want := mecanumRPS(b.geo, 0.2, 0, 0)
	got := port.lastMotor(t)
	for i := range got {
		if !near(float64(got[i]), float64(float32(want[i]))) {
			t.Fatalf("motor %d: %v want %v", i+1, got[i], want[i])
		}
	}
	// +X (right) maps to Hiwonder's −vy.
	b.SetVelocity(ctx, r3.Vector{X: 100}, r3.Vector{}, nil)
	want = mecanumRPS(b.geo, 0, -0.1, 0)
	if got := port.lastMotor(t); !near(float64(got[0]), float64(float32(want[0]))) {
		t.Fatalf("lateral sign: %v want %v", got, want)
	}
	if moving, _ := b.IsMoving(ctx); !moving {
		t.Fatal("IsMoving false after nonzero command")
	}
	b.Stop(ctx, nil)
	if port.lastMotor(t) != ([4]float32{}) {
		t.Fatal("Stop did not zero motors")
	}
}

func TestScaleApplied(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum", LinearScale: 2})
	b.SetVelocity(context.Background(), r3.Vector{Y: 100}, r3.Vector{}, nil)
	want := mecanumRPS(b.geo, 0.2, 0, 0)
	if got := port.lastMotor(t); !near(float64(got[2]), float64(float32(want[2]))) {
		t.Fatalf("got %v want %v", got, want)
	}
}

func TestAckermannRejections(t *testing.T) {
	b, _ := newTestBase(t, BaseConfig{Drive: "ackermann"})
	ctx := context.Background()
	if err := b.Spin(ctx, 90, 30, nil); !errors.Is(err, errSpinInPlace) {
		t.Errorf("Spin: %v", err)
	}
	if err := b.SetVelocity(ctx, r3.Vector{}, r3.Vector{Z: 30}, nil); !errors.Is(err, errSpinInPlace) {
		t.Errorf("SetVelocity turn-only: %v", err)
	}
	if err := b.SetVelocity(ctx, r3.Vector{X: 50, Y: 100}, r3.Vector{}, nil); !errors.Is(err, errLateral) {
		t.Errorf("SetVelocity lateral: %v", err)
	}
}

func lastServo(t *testing.T, p *fakePort) uint16 {
	t.Helper()
	fs := p.written()
	for i := len(fs) - 1; i >= 0; i-- {
		if fs[i].fn == funcPWMServo {
			d := fs[i].data
			return uint16(d[5]) | uint16(d[6])<<8
		}
	}
	t.Fatal("no servo frame")
	return 0
}

func TestAckermannServoEveryCommand(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "ackermann"})
	ctx := context.Background()
	b.SetVelocity(ctx, r3.Vector{Y: 100}, r3.Vector{Z: 30}, nil)
	if s := lastServo(t, port); s <= 1500 {
		t.Fatalf("forward-left servo %d, want > 1500 (left on the bench A1)", s)
	}
	b.SetVelocity(ctx, r3.Vector{Y: 100}, r3.Vector{}, nil)
	if s := lastServo(t, port); s != 1500 {
		t.Fatalf("straight command servo %d, want 1500", s)
	}
}

func TestAckermannSetPowerSteerOnly(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "ackermann"})
	if err := b.SetPower(context.Background(), r3.Vector{}, r3.Vector{Z: 1}, nil); err != nil {
		t.Fatal(err)
	}
	if s := lastServo(t, port); s != 1822 {
		t.Errorf("servo %d, want 1822 (full left on the bench A1: 1500 + 2000·29/180)", s)
	}
	if port.lastMotor(t) != ([4]float32{}) {
		t.Error("steer-only drove the motors")
	}
}

func TestMoveStraightTimedThenStops(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	start := time.Now()
	if err := b.MoveStraight(context.Background(), 30, 100, nil); err != nil { // 0.3 s
		t.Fatal(err)
	}
	if d := time.Since(start); d < 280*time.Millisecond || d > 600*time.Millisecond {
		t.Errorf("took %v, want ~300ms", d)
	}
	if port.lastMotor(t) != ([4]float32{}) {
		t.Error("motors not stopped after move")
	}
	motorFrames := 0
	for _, f := range port.written() {
		if f.fn == funcMotor {
			motorFrames++
		}
	}
	if motorFrames < 4 { // initial stop + first command + ≥1 resend + final stop
		t.Errorf("only %d motor frames; move should resend every 100ms", motorFrames)
	}
}

func TestStopInterruptsMove(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	done := make(chan error)
	go func() { done <- b.MoveStraight(context.Background(), 1000, 100, nil) }() // 10 s
	time.Sleep(50 * time.Millisecond)
	b.Stop(context.Background(), nil)
	select {
	case <-done:
	case <-time.After(time.Second):
		t.Fatal("MoveStraight did not return after Stop")
	}
	if port.lastMotor(t) != ([4]float32{}) {
		t.Error("motors running after Stop")
	}
}

func TestWatchdogStops(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum", WatchdogMS: intp(50)})
	b.SetVelocity(context.Background(), r3.Vector{Y: 100}, r3.Vector{}, nil)
	eventually(t, func() bool { return port.lastMotor(t) == ([4]float32{}) })
	if moving, _ := b.IsMoving(context.Background()); moving {
		t.Error("IsMoving true after watchdog stop")
	}
}

func TestAckermannMaxSteer2025(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "ackermann", MaxSteerDeg: 40})
	if err := b.SetPower(context.Background(), r3.Vector{}, r3.Vector{Z: 1}, nil); err != nil {
		t.Fatal(err)
	}
	if s := lastServo(t, port); s != 1944 { // 1500 + 2000·40/180
		t.Errorf("servo %d, want 1944", s)
	}
	p, _ := b.Properties(context.Background(), nil)
	if !near(p.TurningRadiusMeters, 0.145/math.Tan(40*math.Pi/180)) {
		t.Errorf("turning radius %v", p.TurningRadiusMeters)
	}
}

func TestProperties(t *testing.T) {
	b, _ := newTestBase(t, BaseConfig{Drive: "ackermann"})
	p, _ := b.Properties(context.Background(), nil)
	if !near(p.TurningRadiusMeters, 0.145/math.Tan(29*math.Pi/180)) || !near(p.WidthMeters, 0.133) {
		t.Errorf("%+v", p)
	}
}

func motorFrames(p *fakePort) int {
	n := 0
	for _, f := range p.written() {
		if f.fn == funcMotor {
			n++
		}
	}
	return n
}

func TestCancelledOldMoveDoesNotStopNewer(t *testing.T) {
	b, _ := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctxA, cancelA := context.WithCancel(context.Background())
	doneA := make(chan error, 1)
	go func() { doneA <- b.MoveStraight(ctxA, 1000, 100, nil) }()
	time.Sleep(50 * time.Millisecond)
	cancelA()
	start := time.Now()
	doneB := make(chan error, 1)
	go func() { doneB <- b.MoveStraight(context.Background(), 30, 100, nil) }()
	time.Sleep(100 * time.Millisecond)
	if moving, _ := b.IsMoving(context.Background()); !moving {
		t.Error("newer move was stopped by the cancelled older one")
	}
	if err := <-doneB; err != nil {
		t.Fatal(err)
	}
	if d := time.Since(start); d < 250*time.Millisecond {
		t.Errorf("second move took %v, want ~300ms", d)
	}
	if err := <-doneA; !errors.Is(err, context.Canceled) {
		t.Errorf("A returned %v", err)
	}
}

func TestParentCancelStopsLoneMove(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- b.MoveStraight(ctx, 1000, 100, nil) }()
	time.Sleep(50 * time.Millisecond)
	cancel()
	select {
	case err := <-done:
		if !errors.Is(err, context.Canceled) {
			t.Errorf("err %v", err)
		}
	case <-time.After(time.Second):
		t.Fatal("did not return")
	}
	if port.lastMotor(t) != ([4]float32{}) {
		t.Error("motors running after cancel")
	}
}

func TestCancelledOnEntrySendsNothing(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctx, cancel := context.WithCancel(context.Background())
	cancel()
	n := motorFrames(port)
	if err := b.MoveStraight(ctx, 100, 100, nil); !errors.Is(err, context.Canceled) {
		t.Errorf("MoveStraight: %v", err)
	}
	if err := b.Spin(ctx, 90, 30, nil); !errors.Is(err, context.Canceled) {
		t.Errorf("Spin: %v", err)
	}
	if motorFrames(port) != n {
		t.Error("cancelled call sent a motor frame")
	}
}

func TestStopAfterReadError(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	b.SetVelocity(ctx, r3.Vector{Y: 100}, r3.Vector{}, nil)
	port.w.CloseWithError(errors.New("boom"))
	eventually(t, func() bool { return b.conn.err() != nil })
	b.Stop(ctx, nil)
	if port.lastMotor(t) != ([4]float32{}) {
		t.Fatal("Stop after read error did not put zeros on the wire")
	}
}

func TestNonFiniteRejected(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	nan, inf := math.NaN(), math.Inf(1)
	n := len(port.written())
	errs := []error{
		b.SetVelocity(ctx, r3.Vector{Y: nan}, r3.Vector{}, nil),
		b.SetVelocity(ctx, r3.Vector{Y: inf}, r3.Vector{}, nil),
		b.SetVelocity(ctx, r3.Vector{}, r3.Vector{Z: nan}, nil),
		b.SetPower(ctx, r3.Vector{Y: nan}, r3.Vector{}, nil),
		b.SetPower(ctx, r3.Vector{}, r3.Vector{Z: inf}, nil),
		b.MoveStraight(ctx, 100, nan, nil),
		b.MoveStraight(ctx, 100, inf, nil),
		b.Spin(ctx, nan, 30, nil),
		b.Spin(ctx, 90, nan, nil),
	}
	for i, err := range errs {
		if err == nil {
			t.Errorf("call %d: want error", i)
		}
	}
	if len(port.written()) != n {
		t.Error("non-finite input wrote a frame")
	}
}

func TestMoveStraightBackward(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	done := make(chan error, 1)
	go func() { done <- b.MoveStraight(context.Background(), -1000, 100, nil) }()
	eventually(t, func() bool { return motorFrames(port) >= 2 })
	want := mecanumRPS(b.geo, -0.1, 0, 0)
	got := port.lastMotor(t)
	for i := range got {
		if !near(float64(got[i]), float64(float32(want[i]))) {
			t.Fatalf("motor %d: %v want %v", i+1, got[i], want[i])
		}
	}
	b.Stop(context.Background(), nil)
	<-done
}

func TestSpinNegativeIsClockwise(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	done := make(chan error, 1)
	go func() { done <- b.Spin(context.Background(), -1000, 100, nil) }()
	eventually(t, func() bool { return motorFrames(port) >= 2 })
	want := mecanumRPS(b.geo, 0, 0, -100*math.Pi/180)
	got := port.lastMotor(t)
	for i := range got {
		if !near(float64(got[i]), float64(float32(want[i]))) {
			t.Fatalf("motor %d: %v want %v", i+1, got[i], want[i])
		}
	}
	b.Stop(context.Background(), nil)
	<-done
}

func TestSetPowerFraction(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	b.SetPower(context.Background(), r3.Vector{Y: 0.5}, r3.Vector{}, nil)
	want := mecanumRPS(b.geo, 0.1, 0, 0)
	if got := port.lastMotor(t); !near(float64(got[0]), float64(float32(want[0]))) {
		t.Fatalf("got %v want %v", got, want)
	}
}

func TestAngularScaleApplied(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum", AngularScale: 2})
	b.SetVelocity(context.Background(), r3.Vector{}, r3.Vector{Z: 30}, nil)
	want := mecanumRPS(b.geo, 0, 0, 2*30*math.Pi/180)
	if got := port.lastMotor(t); !near(float64(got[0]), float64(float32(want[0]))) {
		t.Fatalf("got %v want %v", got, want)
	}
}

func TestWatchdogCancelsMove(t *testing.T) {
	// The 100ms resend would feed a 50ms watchdog too late, so it fires mid-move.
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum", WatchdogMS: intp(50)})
	done := make(chan error, 1)
	go func() { done <- b.MoveStraight(context.Background(), 1000, 100, nil) }()
	select {
	case <-done:
	case <-time.After(time.Second):
		t.Fatal("MoveStraight kept running after watchdog stop")
	}
	n := motorFrames(port)
	time.Sleep(250 * time.Millisecond)
	if motorFrames(port) != n || port.lastMotor(t) != ([4]float32{}) {
		t.Error("frames sent after watchdog stop")
	}
}

// Checks the newer command survives; the in-tick "superseded" guard is not deterministically testable.
func TestSupersededMoveLeavesNewerCommand(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	done := make(chan error, 1)
	go func() { done <- b.MoveStraight(ctx, 1000, 100, nil) }()
	time.Sleep(50 * time.Millisecond)
	b.SetVelocity(ctx, r3.Vector{Y: 50}, r3.Vector{}, nil)
	time.Sleep(250 * time.Millisecond)
	want := mecanumRPS(b.geo, 0.05, 0, 0)
	if got := port.lastMotor(t); !near(float64(got[0]), float64(float32(want[0]))) {
		t.Fatalf("got %v want %v", got, want)
	}
	<-done
}

// The bench A1 drove backwards with Hiwonder's signs (motor 2 +, motor 4 − for forward).
func TestAckermannForwardMotorSigns(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "ackermann"})
	if err := b.SetVelocity(context.Background(), r3.Vector{Y: 100}, r3.Vector{}, nil); err != nil {
		t.Fatal(err)
	}
	if m := port.lastMotor(t); !(m[1] < 0 && m[3] > 0 && m[0] == 0 && m[2] == 0) {
		t.Errorf("forward motors %v, want motor 2 < 0, motor 4 > 0", m)
	}
}
