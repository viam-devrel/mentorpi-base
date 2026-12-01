package main

import (
	"context"
	"math"
	"sync"

	"github.com/golang/geo/r3"
	geo "github.com/kellydunn/golang-geo"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/components/powersensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var (
	IMUModel     = family.WithModel("imu")
	BatteryModel = family.WithModel("battery")
)

const gravity = 9.80665

type serialConfig struct {
	SerialPath string `json:"serial_path,omitempty"`
	resource.TriviallyValidateConfig
}

// defaultBoardPath is where the RRC Lite board (CH9102, 1a86:55d4) enumerates on stock Raspberry
// Pi OS. Hiwonder's image adds a /dev/rrc symlink; set serial_path to use it.
const defaultBoardPath = "/dev/ttyACM0"

func (c serialConfig) path() string {
	if c.SerialPath == "" {
		return defaultBoardPath
	}
	return c.SerialPath
}

func init() {
	resource.RegisterComponent(movementsensor.API, IMUModel, resource.Registration[movementsensor.MovementSensor, *serialConfig]{
		Constructor: func(_ context.Context, _ resource.Dependencies, conf resource.Config, logger logging.Logger) (movementsensor.MovementSensor, error) {
			cfg, err := resource.NativeConfig[*serialConfig](conf)
			if err != nil {
				return nil, err
			}
			return newIMU(conf.ResourceName(), *cfg, logger)
		},
	})
	resource.RegisterComponent(powersensor.API, BatteryModel, resource.Registration[powersensor.PowerSensor, *serialConfig]{
		Constructor: func(_ context.Context, _ resource.Dependencies, conf resource.Config, _ logging.Logger) (powersensor.PowerSensor, error) {
			cfg, err := resource.NativeConfig[*serialConfig](conf)
			if err != nil {
				return nil, err
			}
			return newBattery(conf.ResourceName(), *cfg)
		},
	})
}

// sensorConn is the shared part of both sensors: a conn reference released once on Close.
type sensorConn struct {
	conn *conn
	once sync.Once
}

func (s *sensorConn) Close(context.Context) error {
	var err error
	s.once.Do(func() { err = s.conn.release() })
	return err
}

// --- IMU: raw chip frame; set the URDF's -90° about z in the component's frame config.

type mentorIMU struct {
	resource.Named
	sensorConn
}

func newIMU(name resource.Name, cfg serialConfig, _ logging.Logger) (*mentorIMU, error) {
	c, err := acquire(cfg.path())
	if err != nil {
		return nil, err
	}
	return &mentorIMU{Named: name.AsNamed(), sensorConn: sensorConn{conn: c}}, nil
}

func (m *mentorIMU) LinearAcceleration(context.Context, map[string]interface{}) (r3.Vector, error) {
	v, err := fresh(m.conn, &m.conn.imu, "IMU")
	if err != nil {
		return r3.Vector{}, err
	}
	return r3.Vector{X: float64(v[0]) * gravity, Y: float64(v[1]) * gravity, Z: float64(v[2]) * gravity}, nil
}

func (m *mentorIMU) AngularVelocity(context.Context, map[string]interface{}) (spatialmath.AngularVelocity, error) {
	v, err := fresh(m.conn, &m.conn.imu, "IMU")
	if err != nil {
		return spatialmath.AngularVelocity{}, err
	}
	return spatialmath.AngularVelocity{X: float64(v[3]), Y: float64(v[4]), Z: float64(v[5])}, nil
}

func (m *mentorIMU) Position(context.Context, map[string]interface{}) (*geo.Point, float64, error) {
	return nil, 0, movementsensor.ErrMethodUnimplementedPosition
}

func (m *mentorIMU) LinearVelocity(context.Context, map[string]interface{}) (r3.Vector, error) {
	return r3.Vector{}, movementsensor.ErrMethodUnimplementedLinearVelocity
}

func (m *mentorIMU) CompassHeading(context.Context, map[string]interface{}) (float64, error) {
	return 0, movementsensor.ErrMethodUnimplementedCompassHeading
}

func (m *mentorIMU) Orientation(context.Context, map[string]interface{}) (spatialmath.Orientation, error) {
	return nil, movementsensor.ErrMethodUnimplementedOrientation
}

func (m *mentorIMU) Accuracy(context.Context, map[string]interface{}) (*movementsensor.Accuracy, error) {
	return nil, movementsensor.ErrMethodUnimplementedAccuracy
}

func (m *mentorIMU) Properties(context.Context, map[string]interface{}) (*movementsensor.Properties, error) {
	return &movementsensor.Properties{LinearAccelerationSupported: true, AngularVelocitySupported: true}, nil
}

func (m *mentorIMU) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	return movementsensor.DefaultAPIReadings(ctx, m, extra)
}

// --- Battery: 2S Li-ion, SYS 04 value assumed to be millivolts (bench checklist item 1).

type mentorBattery struct {
	resource.Named
	sensorConn
}

func newBattery(name resource.Name, cfg serialConfig) (*mentorBattery, error) {
	c, err := acquire(cfg.path())
	if err != nil {
		return nil, err
	}
	return &mentorBattery{Named: name.AsNamed(), sensorConn: sensorConn{conn: c}}, nil
}

// batteryPercent: linear 6.4 V → 0 %, 8.4 V → 100 %, clamped. ponytail: linear, a 2S discharge curve if anyone needs better.
func batteryPercent(v float64) float64 {
	return math.Max(0, math.Min(100, (v-6.4)/(8.4-6.4)*100))
}

func (b *mentorBattery) Voltage(context.Context, map[string]interface{}) (float64, bool, error) {
	mv, err := fresh(b.conn, &b.conn.battery, "battery")
	if err != nil {
		return 0, false, err
	}
	return float64(mv) / 1000, false, nil
}

func (b *mentorBattery) Current(context.Context, map[string]interface{}) (float64, bool, error) {
	return 0, false, powersensor.ErrMethodUnimplementedCurrent
}

func (b *mentorBattery) Power(context.Context, map[string]interface{}) (float64, error) {
	return 0, powersensor.ErrMethodUnimplementedPower
}

func (b *mentorBattery) Readings(ctx context.Context, _ map[string]interface{}) (map[string]interface{}, error) {
	v, _, err := b.Voltage(ctx, nil)
	if err != nil {
		return nil, err
	}
	return map[string]interface{}{"volts": v, "is_ac": false, "percent": batteryPercent(v)}, nil
}
