package main

import "math"

type geometry struct {
	wheelbase, track, wheelDiameter float64 // meters
	maxSteer                        float64 // rad, ackermann only
}

// Defaults from Hiwonder: mecanum track is what odom_publisher_node.py passes (0.1446), not mecanum.py's 0.1410.
var defaultGeometry = map[string]geometry{
	"mecanum":   {wheelbase: 0.1368, track: 0.1446, wheelDiameter: 0.065},
	"ackermann": {wheelbase: 0.145, track: 0.133, wheelDiameter: 0.067, maxSteer: 29 * math.Pi / 180},
}

// A1 steering limit: 29° on 2024 hardware (shipping ackermann.py; joystick and app nodes use
// 322 µs), 40° on 2025 hardware (Hiwonder's upgrade notice). The GitHub MentorPi-A1 branch's 45° is stale.
// Default 29° is safe on both; max_steer_deg raises it.
const maxSteerLimitDeg = 40

func (g geometry) toRPS(v float64) float64 { return v / (math.Pi * g.wheelDiameter) }

// mecanumRPS ports mecanum.py. vx forward, vy left (m/s), w CCW (rad/s). Left motors are mirrored.
func mecanumRPS(g geometry, vx, vy, w float64) [4]float64 {
	k := w * (g.wheelbase + g.track) / 2
	return [4]float64{
		g.toRPS(-(vx - vy - k)),
		g.toRPS(-(vx + vy - k)),
		g.toRPS(vx + vy + k),
		g.toRPS(vx - vy + k),
	}
}

// ackermannRPS ports ackermann.py with a symmetric ±g.maxSteer clamp (Hiwonder's clamps to + only).
// Motors 2 and 4 are the rear wheels; 1 and 3 are unused. Returns the steering pulse for PWM servo 3.
func ackermannRPS(g geometry, vx, w float64) ([4]float64, float64) {
	if math.Abs(vx) < 1e-8 {
		return [4]float64{}, 1500
	}
	theta := 0.0
	if math.Abs(w) >= 1e-8 {
		theta = math.Max(-g.maxSteer, math.Min(g.maxSteer, math.Atan(g.wheelbase*w/vx)))
	}
	vr := vx + w*g.track/2
	vl := vx - w*g.track/2
	return [4]float64{0, g.toRPS(vl), 0, g.toRPS(-vr)}, steerPulse(theta)
}

// steerPulse maps a steering angle (rad, + = left) to servo µs: 1500 − 2000·deg/180 (left is below 1500).
func steerPulse(theta float64) float64 { return 1500 - 2000*theta/math.Pi }
