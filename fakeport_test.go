package main

import (
	"encoding/hex"
	"encoding/json"
	"os"
	"testing"
)

type vectors struct {
	Frames []struct {
		Name string `json:"name"`
		Hex  string `json:"hex"`
	} `json:"frames"`
	Mecanum []struct {
		VX, VY, W float64
		RPS       []float64 `json:"rps"`
	} `json:"mecanum"`
	Ackermann []struct {
		VX, W float64
		Servo float64   `json:"servo"`
		RPS   []float64 `json:"rps"`
	} `json:"ackermann"`
}

func loadVectors(t *testing.T) vectors {
	t.Helper()
	raw, err := os.ReadFile("testdata/vectors.json")
	if err != nil {
		t.Fatal(err)
	}
	var v vectors
	if err := json.Unmarshal(raw, &v); err != nil {
		t.Fatal(err)
	}
	return v
}

func goldenFrame(t *testing.T, name string) []byte {
	t.Helper()
	for _, f := range loadVectors(t).Frames {
		if f.Name == name {
			b, err := hex.DecodeString(f.Hex)
			if err != nil {
				t.Fatal(err)
			}
			return b
		}
	}
	t.Fatalf("no golden frame %q", name)
	return nil
}
