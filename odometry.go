package main

import (
	"context"
	"errors"
	"math"
	"time"

	"github.com/golang/geo/r3"
	geo "github.com/kellydunn/golang-geo"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

const (
	gyroYawSign = 1.0                    // bench (spec 2 item 1): a CCW spin must read positive yaw
	stillAfter  = time.Second            // zero command this long → parked: learn bias, hold yaw
	maxIMUGap   = 100 * time.Millisecond // longer gaps between IMU frames are not integrated
	biasAlpha   = 0.01                   // EMA weight for the parked gyro bias
)

// yawState is the integrated heading. yaw rad CCW in (−π, π]; rate and bias rad/s.
// Staleness comes from the IMU sample stored alongside it (conn.imu).
type yawState struct {
	yaw, rate, bias float64
}

// yawIntegrator is owned by the conn's read loop; nothing else touches it.
type yawIntegrator struct {
	s    yawState
	last time.Time
}

// step folds in one gyro z sample (deg/s) received at now, given the current command.
func (y *yawIntegrator) step(gzDeg float64, cmd bodyVel, now time.Time) yawState {
	gz := gzDeg * math.Pi / 180 * gyroYawSign
	dt := now.Sub(y.last)
	integrate := dt > 0 && dt <= maxIMUGap
	y.last = now
	if cmd.isZero() && now.Sub(cmd.zeroSince) >= stillAfter {
		y.s.bias += biasAlpha * (gz - y.s.bias)
		y.s.rate = 0
		return y.s
	}
	y.s.rate = gz - y.s.bias
	if integrate {
		y.s.yaw = wrapPi(y.s.yaw + y.s.rate*dt.Seconds())
	}
	return y.s
}

// wrapPi maps an angle to (−π, π].
func wrapPi(a float64) float64 {
	a = math.Remainder(a, 2*math.Pi)
	if a <= -math.Pi {
		a += 2 * math.Pi
	}
	return a
}

var OdometryModel = family.WithModel("odometry")

func init() {
	resource.RegisterComponent(movementsensor.API, OdometryModel, resource.Registration[movementsensor.MovementSensor, *serialConfig]{
		Constructor: func(_ context.Context, _ resource.Dependencies, conf resource.Config, _ logging.Logger) (movementsensor.MovementSensor, error) {
			cfg, err := resource.NativeConfig[*serialConfig](conf)
			if err != nil {
				return nil, err
			}
			return newOdometry(conf.ResourceName(), *cfg)
		},
	})
}

// mentorOdometry reports the base's requested velocity and the IMU-rate yaw in Viam axes
// (+Y forward, +X right). nav-stack integrates position from these; see spec 2 §1.
type mentorOdometry struct {
	resource.Named
	sensorConn
}

func newOdometry(name resource.Name, cfg serialConfig) (*mentorOdometry, error) {
	c, err := acquire(cfg.path())
	if err != nil {
		return nil, err
	}
	return &mentorOdometry{Named: name.AsNamed(), sensorConn: sensorConn{conn: c}}, nil
}

// heading returns the latest yaw state, or the IMU's no-data / stale / link error.
func (o *mentorOdometry) heading() (yawState, error) {
	if _, err := fresh(o.conn, &o.conn.imu, "IMU"); err != nil {
		return yawState{}, err
	}
	p := o.conn.yaw.Load()
	if p == nil {
		return yawState{}, errors.New("no IMU data received from the MentorPi board yet")
	}
	return *p, nil
}

func (o *mentorOdometry) LinearVelocity(context.Context, map[string]interface{}) (r3.Vector, error) {
	if _, err := o.heading(); err != nil {
		return r3.Vector{}, err
	}
	v := o.conn.command()
	return r3.Vector{X: -v.vy, Y: v.vx}, nil
}

func (o *mentorOdometry) AngularVelocity(context.Context, map[string]interface{}) (spatialmath.AngularVelocity, error) {
	s, err := o.heading()
	if err != nil {
		return spatialmath.AngularVelocity{}, err
	}
	return spatialmath.AngularVelocity{Z: s.rate * 180 / math.Pi}, nil
}

func (o *mentorOdometry) Orientation(context.Context, map[string]interface{}) (spatialmath.Orientation, error) {
	s, err := o.heading()
	if err != nil {
		return nil, err
	}
	return &spatialmath.OrientationVectorDegrees{OZ: 1, Theta: s.yaw * 180 / math.Pi}, nil
}

// Readings adds odom_yaw_deg: nav-stack checks readings before GetOrientation, and its angle
// heuristic reads a small orientation theta as radians (spec 2 §1). *_deg keys are always degrees.
func (o *mentorOdometry) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	s, err := o.heading()
	if err != nil {
		return nil, err
	}
	r, err := movementsensor.DefaultAPIReadings(ctx, o, extra)
	if err != nil {
		return nil, err
	}
	r["odom_yaw_deg"] = s.yaw * 180 / math.Pi
	return r, nil
}

func (o *mentorOdometry) Properties(context.Context, map[string]interface{}) (*movementsensor.Properties, error) {
	return &movementsensor.Properties{LinearVelocitySupported: true, AngularVelocitySupported: true, OrientationSupported: true}, nil
}

func (o *mentorOdometry) Position(context.Context, map[string]interface{}) (*geo.Point, float64, error) {
	return nil, 0, movementsensor.ErrMethodUnimplementedPosition
}

func (o *mentorOdometry) CompassHeading(context.Context, map[string]interface{}) (float64, error) {
	return 0, movementsensor.ErrMethodUnimplementedCompassHeading
}

func (o *mentorOdometry) LinearAcceleration(context.Context, map[string]interface{}) (r3.Vector, error) {
	return r3.Vector{}, movementsensor.ErrMethodUnimplementedLinearAcceleration
}

func (o *mentorOdometry) Accuracy(context.Context, map[string]interface{}) (*movementsensor.Accuracy, error) {
	return nil, movementsensor.ErrMethodUnimplementedAccuracy
}
