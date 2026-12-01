package main

import (
	"context"
	"encoding/binary"
	"errors"
	"math"
	"reflect"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/movementsensor"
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
	// single step: EMA weight and rate reset
	var y2 yawIntegrator
	y2.s.rate = 1
	s = y2.step(0.5, still, t0)
	if !within(s.bias, 0.01*0.5*math.Pi/180, 1e-15) || s.rate != 0 {
		t.Errorf("single parked step: bias %v rate %v", s.bias, s.rate)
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
	cmd := bodyVel{zeroSince: t0}
	s := feedYaw(&y, 10, cmd, t0, 100, 10*time.Millisecond) // t0 .. t0+0.99 s
	if want := 0.99 * 10 * math.Pi / 180; !within(s.yaw, want, 1e-9) {
		t.Fatalf("yaw %v, want %v: must integrate until stillAfter", s.yaw, want)
	}
	s2 := y.step(10, cmd, t0.Add(time.Second))
	if s2.yaw != s.yaw || s2.rate != 0 {
		t.Errorf("at stillAfter: yaw %v (was %v) rate %v, want held and 0", s2.yaw, s.yaw, s2.rate)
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
	prev := s.yaw
	s = y.step(10, mv, t0.Add(310*time.Millisecond)) // exactly maxIMUGap: integrates
	if want := prev + 10*math.Pi/180*0.1; !within(s.yaw, want, 1e-12) {
		t.Errorf("yaw %v, want %v: a gap of exactly maxIMUGap must integrate", s.yaw, want)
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
	if wrapPi(-math.Pi) != math.Pi || !within(wrapPi(-math.Pi-0.01), math.Pi-0.01, 1e-12) {
		t.Errorf("wrapPi lower edge: %v, %v", wrapPi(-math.Pi), wrapPi(-math.Pi-0.01))
	}
}

// imuFrame builds an IMU frame: az = 1 g, gz = gzDeg deg/s, everything else 0.
func imuFrame(gzDeg float32) []byte {
	data := make([]byte, 24)
	binary.LittleEndian.PutUint32(data[8:], math.Float32bits(1))
	binary.LittleEndian.PutUint32(data[20:], math.Float32bits(gzDeg))
	return encode(funcIMU, data)
}

func newTestOdometry(t *testing.T, cfg BaseConfig) (*mentorBase, *mentorOdometry, *fakePort) {
	t.Helper()
	b, port := newTestBase(t, cfg)
	o, err := newOdometry(movementsensor.Named("odom"), serialConfig{})
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { o.Close(context.Background()) })
	return b, o, port
}

func TestOdometryEndToEnd(t *testing.T) {
	b, o, port := newTestOdometry(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	if _, err := o.LinearVelocity(ctx, nil); err == nil {
		t.Fatal("want no-data error before the first IMU frame")
	}
	if err := b.SetVelocity(ctx, r3.Vector{X: 100, Y: 200}, r3.Vector{Z: 30}, nil); err != nil {
		t.Fatal(err)
	}
	for i := 0; i < 5; i++ {
		port.send(t, imuFrame(20))
		time.Sleep(10 * time.Millisecond)
	}
	eventually(t, func() bool { a, err := o.AngularVelocity(ctx, nil); return err == nil && a.Z > 19 })

	v, err := o.LinearVelocity(ctx, nil)
	if err != nil || !near(v.X, 0.1) || !near(v.Y, 0.2) || v.Z != 0 { // Viam axes: X right, Y forward
		t.Errorf("LinearVelocity %v %v", v, err)
	}
	ori, err := o.Orientation(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	ov := ori.OrientationVectorDegrees()
	yawDeg := ov.Theta
	if ov.OX != 0 || ov.OY != 0 || ov.OZ != 1 {
		t.Errorf("orientation axis %+v, want (0,0,1)", ov)
	}
	if yawDeg <= 0 {
		t.Errorf("yaw %v, want > 0 after a CCW gyro rate", yawDeg)
	}
	r, err := o.Readings(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	if got, ok := r["odom_yaw_deg"].(float64); !ok || !within(got, yawDeg, 1e-6) {
		t.Errorf("odom_yaw_deg %v, want %v", r["odom_yaw_deg"], yawDeg)
	}
	if r["linear_velocity"] == nil || r["angular_velocity"] == nil || r["orientation"] == nil {
		t.Errorf("readings missing API values: %v", r)
	}

	if err := b.Stop(ctx, nil); err != nil {
		t.Fatal(err)
	}
	if v, _ := o.LinearVelocity(ctx, nil); v != (r3.Vector{}) {
		t.Errorf("after Stop LinearVelocity %v", v)
	}
}

func TestOdometryWithoutBaseReadsZeroCommand(t *testing.T) {
	stats := useFakePorts(t)
	o, err := newOdometry(movementsensor.Named("odom"), serialConfig{})
	if err != nil {
		t.Fatal(err)
	}
	defer o.Close(context.Background())
	_, port := stats()
	port.send(t, imuFrame(0))
	eventually(t, func() bool { _, err := o.LinearVelocity(context.Background(), nil); return err == nil })
	if v, _ := o.LinearVelocity(context.Background(), nil); v != (r3.Vector{}) {
		t.Errorf("no base: LinearVelocity %v, want zero", v)
	}
}

func TestOdometryStale(t *testing.T) {
	_, o, port := newTestOdometry(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	port.send(t, imuFrame(0))
	eventually(t, func() bool { _, err := o.Orientation(ctx, nil); return err == nil })
	old := staleAfter
	staleAfter = 0 // only this goroutine calls fresh
	defer func() { staleAfter = old }()
	for name, err := range map[string]error{
		"LinearVelocity":  func() error { _, err := o.LinearVelocity(ctx, nil); return err }(),
		"AngularVelocity": func() error { _, err := o.AngularVelocity(ctx, nil); return err }(),
		"Orientation":     func() error { _, err := o.Orientation(ctx, nil); return err }(),
		"Readings":        func() error { _, err := o.Readings(ctx, nil); return err }(),
	} {
		if err == nil {
			t.Errorf("%s: want stale error", name)
		}
	}
}

func TestOdometryPropertiesAndUnimplemented(t *testing.T) {
	_, o, _ := newTestOdometry(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	p, err := o.Properties(ctx, nil)
	want := &movementsensor.Properties{LinearVelocitySupported: true, AngularVelocitySupported: true, OrientationSupported: true}
	if err != nil || !reflect.DeepEqual(p, want) {
		t.Errorf("Properties %+v %v", p, err)
	}
	_, _, errPos := o.Position(ctx, nil)
	_, errHead := o.CompassHeading(ctx, nil)
	_, errAcc := o.LinearAcceleration(ctx, nil)
	_, errAccy := o.Accuracy(ctx, nil)
	for _, c := range []struct{ got, want error }{
		{errPos, movementsensor.ErrMethodUnimplementedPosition},
		{errHead, movementsensor.ErrMethodUnimplementedCompassHeading},
		{errAcc, movementsensor.ErrMethodUnimplementedLinearAcceleration},
		{errAccy, movementsensor.ErrMethodUnimplementedAccuracy},
	} {
		if !errors.Is(c.got, c.want) {
			t.Errorf("%v, want %v", c.got, c.want)
		}
	}
}
