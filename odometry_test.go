package main

import (
	"context"
	"encoding/binary"
	"math"
	"testing"
	"time"

	"github.com/golang/geo/r3"
)

func within(a, b, tol float64) bool { return math.Abs(a-b) <= tol }

func TestCommandRecordedBeforeScale(t *testing.T) {
	b, _ := newTestBase(t, BaseConfig{Drive: "mecanum", LinearScale: 2, AngularScale: 3})
	ctx := context.Background()
	if err := b.SetVelocity(ctx, r3.Vector{X: 100, Y: 200}, r3.Vector{Z: 30}, nil); err != nil {
		t.Fatal(err)
	}
	got := b.conn.command()
	if !near(got.vx, 0.2) || !near(got.vy, -0.1) || !near(got.w, 30*math.Pi/180) || !got.zeroSince.IsZero() {
		t.Errorf("command %+v", got)
	}
	if err := b.Stop(ctx, nil); err != nil {
		t.Fatal(err)
	}
	if got := b.conn.command(); !got.isZero() || got.zeroSince.IsZero() {
		t.Errorf("after Stop %+v", got)
	}
}

func TestZeroSinceMovesOnlyOnTransition(t *testing.T) {
	useFakePorts(t)
	c, err := acquire("/dev/rrc")
	if err != nil {
		t.Fatal(err)
	}
	defer c.release()
	if got := c.command(); !got.isZero() || !got.zeroSince.Equal(c.opened) {
		t.Fatalf("before any command: %+v, opened %v", got, c.opened)
	}
	c.setCmd(0, 0, 0)
	if got := c.command(); !got.zeroSince.Equal(c.opened) {
		t.Fatalf("zero→zero moved zeroSince: %+v", got)
	}
	c.setCmd(0.1, 0, 0)
	time.Sleep(2 * time.Millisecond)
	c.setCmd(0, 0, 0)
	first := c.command().zeroSince
	if !first.After(c.opened) {
		t.Fatalf("nonzero→zero did not set zeroSince: %v", first)
	}
	time.Sleep(5 * time.Millisecond)
	c.setCmd(0, 0, 0) // nav-stack parks by resending zeros
	if got := c.command().zeroSince; !got.Equal(first) {
		t.Errorf("repeated zero moved zeroSince %v → %v", first, got)
	}
}

func TestSteerOnlyStoresZero(t *testing.T) {
	b, _ := newTestBase(t, BaseConfig{Drive: "ackermann"})
	ctx := context.Background()
	if err := b.SetVelocity(ctx, r3.Vector{Y: 100}, r3.Vector{Z: 10}, nil); err != nil {
		t.Fatal(err)
	}
	if b.conn.command().isZero() {
		t.Fatal("drive not recorded")
	}
	if err := b.SetPower(ctx, r3.Vector{}, r3.Vector{Z: 1}, nil); err != nil {
		t.Fatal(err)
	}
	if !b.conn.command().isZero() {
		t.Error("steer-only SetPower did not store zero")
	}
}

func TestReleaseStoresZero(t *testing.T) {
	useFakePorts(t)
	c, err := acquire("/dev/rrc")
	if err != nil {
		t.Fatal(err)
	}
	c.setCmd(0.1, 0, 0)
	c.release()
	if !c.command().isZero() {
		t.Error("release did not store zero")
	}
}

func TestFailedWriteRecordsNoCommand(t *testing.T) {
	b, port := newTestBase(t, BaseConfig{Drive: "mecanum"})
	port.w.Close()
	eventually(t, func() bool { return b.conn.err() != nil })
	if err := b.SetVelocity(context.Background(), r3.Vector{Y: 100}, r3.Vector{}, nil); err == nil {
		t.Fatal("expected write error")
	}
	if !b.conn.command().isZero() {
		t.Error("failed write recorded a command")
	}
}

func feedYaw(y *yawIntegrator, gzDeg float64, cmd bodyVel, t0 time.Time, n int, every time.Duration) yawState {
	var s yawState
	for i := 0; i < n; i++ {
		s = y.step(gzDeg, cmd, t0.Add(time.Duration(i)*every))
	}
	return s
}

func TestYawStillLearnsBiasAndHolds(t *testing.T) {
	var y yawIntegrator
	t0 := time.Unix(1000, 0)
	still := bodyVel{zeroSince: t0.Add(-2 * time.Second)}
	s := feedYaw(&y, 0.5, still, t0, 500, 10*time.Millisecond)
	want := 0.5 * math.Pi / 180
	if !within(s.bias, want, 0.02*want) {
		t.Errorf("bias %v, want ≈ %v", s.bias, want)
	}
	if s.yaw != 0 || s.rate != 0 {
		t.Errorf("parked: yaw %v rate %v, want 0 0", s.yaw, s.rate)
	}
}

func TestYawIntegratesWhileMoving(t *testing.T) {
	var y yawIntegrator
	y.s.bias = 0.5 * math.Pi / 180
	s := feedYaw(&y, 10.5, bodyVel{vx: 0.1}, time.Unix(1000, 0), 101, 10*time.Millisecond) // 100 intervals = 1 s
	want := 10 * math.Pi / 180
	if !within(s.yaw, want, 1e-9) || !within(s.rate, want, 1e-9) {
		t.Errorf("yaw %v rate %v, want %v", s.yaw, s.rate, want)
	}
}

func TestYawIntegratesUntilStillForOneSecond(t *testing.T) {
	var y yawIntegrator
	t0 := time.Unix(1000, 0)
	s := feedYaw(&y, 10, bodyVel{zeroSince: t0}, t0, 51, 10*time.Millisecond) // 0.5 s after stopping
	if s.yaw <= 0 {
		t.Errorf("yaw %v: must keep integrating for stillAfter after a stop", s.yaw)
	}
}

func TestYawSkipsGaps(t *testing.T) {
	var y yawIntegrator
	t0 := time.Unix(1000, 0)
	mv := bodyVel{w: 1}
	y.step(10, mv, t0)
	if s := y.step(10, mv, t0.Add(200*time.Millisecond)); s.yaw != 0 {
		t.Fatalf("integrated across a 200 ms gap: %v", s.yaw)
	}
	s := y.step(10, mv, t0.Add(210*time.Millisecond))
	if want := 10 * math.Pi / 180 * 0.01; !within(s.yaw, want, 1e-12) {
		t.Errorf("yaw %v, want %v", s.yaw, want)
	}
}

func TestYawWraps(t *testing.T) {
	var y yawIntegrator
	y.s.yaw = math.Pi - 0.01
	t0 := time.Unix(1000, 0)
	mv := bodyVel{w: 1}
	y.step(0, mv, t0)
	s := y.step(180, mv, t0.Add(10*time.Millisecond)) // +π/100
	if want := -math.Pi + (math.Pi/100 - 0.01); !within(s.yaw, want, 1e-12) {
		t.Errorf("yaw %v, want %v", s.yaw, want)
	}
}

// imuFrame builds an IMU frame: az = 1 g, gz = gzDeg deg/s, everything else 0.
func imuFrame(gzDeg float32) []byte {
	data := make([]byte, 24)
	binary.LittleEndian.PutUint32(data[8:], math.Float32bits(1))
	binary.LittleEndian.PutUint32(data[20:], math.Float32bits(gzDeg))
	return encode(funcIMU, data)
}
