package main

import (
	"bytes"
	"context"
	"encoding/json"
	"flag"
	"math"
	"os"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/pointcloud"
)

var update = flag.Bool("update", false, "rewrite testdata/navstack_inputs.json")

// TestWriteNavstackInputs records our odometry and lidar outputs for testdata/navstack_check.py.
func TestWriteNavstackInputs(t *testing.T) {
	if !*update {
		t.Skip("run with -update to regenerate testdata/navstack_inputs.json")
	}
	b, o, port := newTestOdometry(t, BaseConfig{Drive: "mecanum"})
	ctx := context.Background()
	if err := b.SetVelocity(ctx, r3.Vector{Y: 200}, r3.Vector{}, nil); err != nil { // forward 0.2 m/s
		t.Fatal(err)
	}
	port.send(t, imuFrame(0))
	eventually(t, func() bool { _, err := o.Orientation(ctx, nil); return err == nil })
	small := yawState{yaw: 3 * math.Pi / 180} // the radians-heuristic trap
	o.conn.yaw.Store(&small)

	lv, err := o.LinearVelocity(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	av, err := o.AngularVelocity(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	ori, err := o.Orientation(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	readings, err := o.Readings(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}

	pc := pointcloud.NewBasicEmpty()
	for _, p := range []r3.Vector{{X: 1000}, {Y: -1000}, {X: -500, Y: 500}} {
		pc.Set(p, nil)
	}
	var pcd bytes.Buffer
	if err := pointcloud.ToPCD(pc, &pcd, pointcloud.PCDBinary); err != nil {
		t.Fatal(err)
	}

	out := map[string]interface{}{
		"linear_velocity":    []float64{lv.X, lv.Y, lv.Z},
		"angular_velocity_z": av.Z,
		"orientation_ov_deg": ori.OrientationVectorDegrees(),
		"odom_yaw_deg":       readings["odom_yaw_deg"],
		"pcd_binary":         pcd.Bytes(), // base64 in JSON
		"pcd_points_m":       [][]float64{{1, 0, 0}, {0, -1, 0}, {-0.5, 0.5, 0}},
	}
	raw, err := json.MarshalIndent(out, "", " ")
	if err != nil {
		t.Fatal(err)
	}
	if err := os.WriteFile("testdata/navstack_inputs.json", append(raw, '\n'), 0o644); err != nil {
		t.Fatal(err)
	}
}
