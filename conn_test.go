package main

import (
	"errors"
	"strings"
	"sync"
	"testing"
)

func TestConcurrentAcquireOpensOnce(t *testing.T) {
	stats := useFakePorts(t)
	const n = 20
	conns := make([]*conn, n)
	var wg sync.WaitGroup
	for i := 0; i < n; i++ {
		wg.Add(1)
		go func(i int) {
			defer wg.Done()
			c, err := acquire("/dev/rrc")
			if err != nil {
				t.Error(err)
			}
			conns[i] = c
		}(i)
	}
	wg.Wait()
	opened, port := stats()
	if opened != 1 {
		t.Fatalf("opened %d ports, want 1", opened)
	}
	for _, c := range conns[1:] {
		if c != conns[0] {
			t.Fatal("acquire returned different conns")
		}
	}

	for _, c := range conns {
		wg.Add(1)
		go func(c *conn) { defer wg.Done(); c.release() }(c)
	}
	wg.Wait()
	if !port.closed.Load() {
		t.Fatal("port not closed after last release")
	}
	if got := port.lastMotor(t); got != ([4]float32{}) {
		t.Fatalf("last motor frame %v, want zeros", got)
	}
	registryMu.Lock()
	defer registryMu.Unlock()
	if len(registry) != 0 {
		t.Fatalf("registry not empty: %v", registry)
	}
}

func TestReleaseThenAcquireReopens(t *testing.T) {
	stats := useFakePorts(t)
	c, _ := acquire("/dev/rrc")
	c.release()
	c, _ = acquire("/dev/rrc")
	defer c.release()
	if opened, _ := stats(); opened != 2 {
		t.Fatalf("opened %d, want 2", opened)
	}
}

func TestReaderFillsSlots(t *testing.T) {
	stats := useFakePorts(t)
	c, _ := acquire("/dev/rrc")
	defer c.release()
	_, port := stats()
	port.send(t, goldenFrame(t, "imu"))
	port.send(t, goldenFrame(t, "sys_battery"))
	eventually(t, func() bool { return c.battery.Load() != nil })

	imu, err := fresh(c, &c.imu, "IMU")
	if err != nil {
		t.Fatal(err)
	}
	if want := [6]float32{0.01, -0.02, 1.0, 0.5, -1.5, 2.25}; imu != want {
		t.Errorf("imu %v want %v", imu, want)
	}
	if mv, _ := fresh(c, &c.battery, "battery"); mv != 7400 {
		t.Errorf("battery %d want 7400", mv)
	}
}

func TestFreshErrors(t *testing.T) {
	useFakePorts(t)
	c, _ := acquire("/dev/rrc")
	defer c.release()
	if _, err := fresh(c, &c.imu, "IMU"); err == nil {
		t.Error("want error before any frame")
	}
	old := staleAfter
	staleAfter = 0
	defer func() { staleAfter = old }()
	c.imu.Store(&sample[[6]float32]{})
	if _, err := fresh(c, &c.imu, "IMU"); err == nil {
		t.Error("want stale error")
	}
}

func TestOverReleaseIsHarmless(t *testing.T) {
	stats := useFakePorts(t)
	a, _ := acquire("/dev/rrc")
	_, portA := stats()
	a.release()
	b, _ := acquire("/dev/rrc")
	n := len(portA.written())
	if err := a.release(); err != nil {
		t.Fatal(err)
	}
	if len(portA.written()) != n {
		t.Fatal("extra release wrote to the closed port")
	}
	c, _ := acquire("/dev/rrc")
	if c != b {
		t.Fatal("over-release evicted the live conn")
	}
	if opened, _ := stats(); opened != 2 {
		t.Fatalf("opened %d, want 2", opened)
	}
	b.release()
	c.release()
}

func TestReadErrorSurfaces(t *testing.T) {
	stats := useFakePorts(t)
	c, _ := acquire("/dev/rrc")
	_, port := stats()
	port.w.CloseWithError(errors.New("boom"))
	eventually(t, func() bool { return c.err() != nil })
	if _, err := fresh(c, &c.imu, "IMU"); err == nil || !strings.Contains(err.Error(), "boom") {
		t.Errorf("fresh err %v, want boom", err)
	}
	if err := c.write(funcMotor, motorPayload([4]float64{})); err == nil || !strings.Contains(err.Error(), "boom") {
		t.Errorf("write err %v, want boom", err)
	}
	c.release()
	if got := port.lastMotor(t); got != ([4]float32{}) {
		t.Fatalf("last motor frame %v, want zeros", got)
	}
}
