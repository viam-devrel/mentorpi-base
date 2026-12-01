package main

import (
	"context"
	"errors"
	"testing"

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
	port.send(t, goldenFrame(t, "imu")) // 0.01, -0.02, 1.0 g; 0.5, -1.5, 2.25 deg/s
	eventually(t, func() bool { _, err := imu.LinearAcceleration(ctx, nil); return err == nil })

	a, _ := imu.LinearAcceleration(ctx, nil)
	if !near(a.Z, float64(float32(1.0))*9.80665) || !near(a.X, float64(float32(0.01))*9.80665) {
		t.Errorf("accel %v", a)
	}
	w, _ := imu.AngularVelocity(ctx, nil)
	if !near(w.Z, 2.25) || !near(w.Y, -1.5) {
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
