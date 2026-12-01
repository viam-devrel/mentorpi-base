package main

import (
	"context"
	"errors"
	"reflect"
	"testing"
	"time"

	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/components/powersensor"
	"go.viam.com/rdk/logging"
)

func newTestSensors(t *testing.T) (*mentorIMU, *mentorBattery, *fakePort) {
	t.Helper()
	stats := useFakePorts(t)
	imu, err := newIMU(movementsensor.Named("imu"), serialConfig{}, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	bat, err := newBattery(powersensor.Named("bat"), serialConfig{})
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() {
		imu.Close(context.Background())
		bat.Close(context.Background())
	})
	_, port := stats()
	return imu, bat, port
}

func TestIMUReadings(t *testing.T) {
	imu, _, port := newTestSensors(t)
	ctx := context.Background()
	if _, err := imu.LinearAcceleration(ctx, nil); err == nil {
		t.Fatal("want no-data error before first frame")
	}
	if _, err := imu.AngularVelocity(ctx, nil); err == nil {
		t.Fatal("want no-data gyro error before first frame")
	}
	port.send(t, goldenFrame(t, "imu")) // 0.01, -0.02, 1.0 g; 0.5, -1.5, 2.25 deg/s
	eventually(t, func() bool { _, err := imu.LinearAcceleration(ctx, nil); return err == nil })

	a, _ := imu.LinearAcceleration(ctx, nil)
	if !near(a.X, float64(float32(0.01))*9.80665) || !near(a.Y, float64(float32(-0.02))*9.80665) || !near(a.Z, float64(float32(1.0))*9.80665) {
		t.Errorf("accel %v", a)
	}
	w, _ := imu.AngularVelocity(ctx, nil)
	if !near(w.X, 0.5) || !near(w.Y, -1.5) || !near(w.Z, 2.25) {
		t.Errorf("gyro %v", w)
	}
	if _, err := imu.Orientation(ctx, nil); !errors.Is(err, movementsensor.ErrMethodUnimplementedOrientation) {
		t.Errorf("Orientation: %v", err)
	}
	r, err := imu.Readings(ctx, nil)
	if err != nil || r["linear_acceleration"] == nil || r["angular_velocity"] == nil {
		t.Errorf("Readings %v %v", r, err)
	}
}

func TestBatteryReadings(t *testing.T) {
	_, bat, port := newTestSensors(t)
	ctx := context.Background()
	if _, _, err := bat.Voltage(ctx, nil); err == nil {
		t.Fatal("want no-data error before first frame")
	}
	port.send(t, goldenFrame(t, "sys_battery")) // 7400
	eventually(t, func() bool { _, _, err := bat.Voltage(ctx, nil); return err == nil })
	v, isAC, _ := bat.Voltage(ctx, nil)
	if !near(v, 7.4) || isAC {
		t.Errorf("voltage %v ac=%v", v, isAC)
	}
	r, _ := bat.Readings(ctx, nil)
	if !near(r["percent"].(float64), 50) {
		t.Errorf("percent %v", r["percent"])
	}
	if _, _, err := bat.Current(ctx, nil); !errors.Is(err, powersensor.ErrMethodUnimplementedCurrent) {
		t.Errorf("Current: %v", err)
	}
}

func TestBatteryPercentClamps(t *testing.T) {
	for v, want := range map[float64]float64{6.0: 0, 6.4: 0, 7.4: 50, 8.4: 100, 9.0: 100} {
		if got := batteryPercent(v); !near(got, want) {
			t.Errorf("%v V: %v want %v", v, got, want)
		}
	}
}

func TestUnimplementedMethods(t *testing.T) {
	imu, bat, _ := newTestSensors(t)
	ctx := context.Background()
	_, _, errPos := imu.Position(ctx, nil)
	_, errVel := imu.LinearVelocity(ctx, nil)
	_, errHead := imu.CompassHeading(ctx, nil)
	_, errOri := imu.Orientation(ctx, nil)
	_, errAcc := imu.Accuracy(ctx, nil)
	_, _, errCur := bat.Current(ctx, nil)
	_, errPow := bat.Power(ctx, nil)
	for _, c := range []struct {
		name      string
		got, want error
	}{
		{"Position", errPos, movementsensor.ErrMethodUnimplementedPosition},
		{"LinearVelocity", errVel, movementsensor.ErrMethodUnimplementedLinearVelocity},
		{"CompassHeading", errHead, movementsensor.ErrMethodUnimplementedCompassHeading},
		{"Orientation", errOri, movementsensor.ErrMethodUnimplementedOrientation},
		{"Accuracy", errAcc, movementsensor.ErrMethodUnimplementedAccuracy},
		{"Current", errCur, powersensor.ErrMethodUnimplementedCurrent},
		{"Power", errPow, powersensor.ErrMethodUnimplementedPower},
	} {
		if !errors.Is(c.got, c.want) {
			t.Errorf("%s: %v want %v", c.name, c.got, c.want)
		}
	}
}

func TestIMUProperties(t *testing.T) {
	imu, _, _ := newTestSensors(t)
	got, err := imu.Properties(context.Background(), nil)
	want := &movementsensor.Properties{LinearAccelerationSupported: true, AngularVelocitySupported: true}
	if err != nil || !reflect.DeepEqual(got, want) {
		t.Errorf("Properties %+v %v", got, err)
	}
}

func TestBatteryStale(t *testing.T) {
	old := staleAfter
	staleAfter = 30 * time.Millisecond
	defer func() { staleAfter = old }()
	_, bat, port := newTestSensors(t)
	ctx := context.Background()
	port.send(t, goldenFrame(t, "sys_battery"))
	eventually(t, func() bool { _, _, err := bat.Voltage(ctx, nil); return err == nil })
	time.Sleep(60 * time.Millisecond)
	if _, _, err := bat.Voltage(ctx, nil); err == nil {
		t.Error("Voltage: want stale error")
	}
	if _, err := bat.Readings(ctx, nil); err == nil {
		t.Error("Readings: want stale error")
	}
}

func TestIMUCloseTwiceKeepsSharedConn(t *testing.T) {
	imu, bat, port := newTestSensors(t)
	extra, err := acquire("/dev/rrc")
	if err != nil {
		t.Fatal(err)
	}
	defer extra.release()
	imu.Close(context.Background())
	imu.Close(context.Background())
	if port.closed.Load() {
		t.Fatal("port closed by double Close of one holder")
	}
	port.send(t, goldenFrame(t, "sys_battery"))
	eventually(t, func() bool { _, _, err := bat.Voltage(context.Background(), nil); return err == nil })
}
