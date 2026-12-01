package main

import (
	"math"
	"time"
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
	integrate := !y.last.IsZero() && dt > 0 && dt <= maxIMUGap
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
