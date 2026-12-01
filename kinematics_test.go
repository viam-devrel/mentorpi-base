package main

import (
	"math"
	"testing"
)

func near(a, b float64) bool { return math.Abs(a-b) < 1e-9 }

func TestMecanumMatchesHiwonder(t *testing.T) {
	g := defaultGeometry["mecanum"]
	for _, c := range loadVectors(t).Mecanum {
		got := mecanumRPS(g, c.VX, c.VY, c.W)
		for i := range got {
			if !near(got[i], c.RPS[i]) {
				t.Errorf("(%v,%v,%v) motor %d: got %v want %v", c.VX, c.VY, c.W, i+1, got[i], c.RPS[i])
			}
		}
	}
}

func TestAckermannMatchesHiwonder(t *testing.T) {
	g := defaultGeometry["ackermann"]
	v := loadVectors(t).Ackermann
	if len(v) == 0 {
		t.Fatal("no ackermann vectors")
	}
	for _, c := range v {
		rps, pulse := ackermannRPS(g, c.VX, c.W)
		if !near(pulse, c.Servo) {
			t.Errorf("(%v,%v) servo: got %v want %v", c.VX, c.W, pulse, c.Servo)
		}
		for i := range rps {
			if !near(rps[i], c.RPS[i]) {
				t.Errorf("(%v,%v) motor %d: got %v want %v", c.VX, c.W, i+1, rps[i], c.RPS[i])
			}
		}
	}
}

func TestAckermannClampIsSymmetric(t *testing.T) {
	g := defaultGeometry["ackermann"]
	left, right := 1500-2000*29.0/180, 1500+2000*29.0/180 // shipping ackermann.py: 1500 − 2000·deg/180, ±29°
	if _, p := ackermannRPS(g, 0.05, 3); !near(p, left) {
		t.Errorf("hard left pulse %v, want %v", p, left)
	}
	if _, p := ackermannRPS(g, 0.05, -3); !near(p, right) {
		t.Errorf("hard right pulse %v, want %v", p, right)
	}
}

func TestAckermannStoppedCentersAndZeros(t *testing.T) {
	rps, p := ackermannRPS(defaultGeometry["ackermann"], 0, 0.5)
	if rps != ([4]float64{}) || p != 1500 {
		t.Errorf("got %v %v", rps, p)
	}
}
