package main

import (
	"context"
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
