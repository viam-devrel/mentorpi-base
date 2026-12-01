package main

import (
	"encoding/binary"
	"math"
	"os"
	"testing"
)

// ydTestPacket builds a checksummed packet; angles in degrees, distances in mm.
func ydTestPacket(fsa, lsa float64, dists []uint16) []byte {
	p := make([]byte, ydHeaderLen+ydSampleLen*len(dists))
	p[0], p[1], p[3] = 0xAA, 0x55, byte(len(dists))
	binary.LittleEndian.PutUint16(p[4:], uint16(fsa*64)<<1|1)
	binary.LittleEndian.PutUint16(p[6:], uint16(lsa*64)<<1|1)
	for k, d := range dists {
		p[ydHeaderLen+ydSampleLen*k] = 100
		binary.LittleEndian.PutUint16(p[ydHeaderLen+ydSampleLen*k+1:], d<<2|1) // low bits are flags
	}
	binary.LittleEndian.PutUint16(p[8:], ydChecksum(p, len(dists)))
	return p
}

func TestYDDecodeAcrossWrap(t *testing.T) {
	var dec ydDecoder
	pks := dec.feed(append([]byte{0x00, 0xAA}, ydTestPacket(350, 10, []uint16{1000, 0, 2000, 3000, 4000})...))
	if len(pks) != 1 {
		t.Fatalf("got %d packets, want 1", len(pks))
	}
	want := []ldPoint{{350, 1000}, {0, 2000}, {5, 3000}, {10, 4000}} // the 0 mm return is dropped
	got := pks[0].points
	if len(got) != len(want) || pks[0].start != 350 {
		t.Fatalf("got start %v points %v, want 350 %v", pks[0].start, got, want)
	}
	for i := range want {
		if math.Abs(got[i].angle-want[i].angle) > 1e-9 || got[i].distMM != want[i].distMM {
			t.Errorf("point %d: got %v, want %v", i, got[i], want[i])
		}
	}
}

func TestYDRejectsBadChecksumAndCheckBit(t *testing.T) {
	good := ydTestPacket(10, 20, []uint16{500, 600})
	badCS := append([]byte(nil), good...)
	badCS[11] ^= 0x10
	noCheckBit := ydTestPacket(10, 20, []uint16{500, 600})
	noCheckBit[4] &^= 1
	binary.LittleEndian.PutUint16(noCheckBit[8:], ydChecksum(noCheckBit, 2))
	var dec ydDecoder
	stream := append(append(append([]byte(nil), badCS...), noCheckBit...), good...)
	if pks := dec.feed(stream); len(pks) != 1 {
		t.Fatalf("got %d packets, want only the good one", len(pks))
	}
}

// TestYDCapture replays bytes recorded from the MentorPi M1's lidar (YDLIDAR T-mini, 10 Hz). The
// capture was taken alongside the module's own reader, so roughly half the packets are torn.
func TestYDCapture(t *testing.T) {
	raw, err := os.ReadFile("testdata/tmini.bin")
	if err != nil {
		t.Fatal(err)
	}
	var whole ydDecoder
	pks := whole.feed(raw)
	if len(pks) < 90 {
		t.Fatalf("%d packets, want ≥ 90", len(pks))
	}
	for _, pk := range pks {
		for _, p := range pk.points {
			if p.angle < 0 || p.angle >= 360 || p.distMM > 16000 {
				t.Fatalf("implausible point %v", p)
			}
		}
	}
	for size := 1; size <= 50; size += 7 {
		var dec ydDecoder
		n := 0
		for i := 0; i < len(raw); i += size {
			n += len(dec.feed(raw[i:min(i+size, len(raw))]))
		}
		if n != len(pks) {
			t.Errorf("chunk %d: %d packets, want %d", size, n, len(pks))
		}
	}
	auto := newAutoDecoder()
	if n := len(auto.feed(raw)); n != len(pks) {
		t.Errorf("auto decoder: %d packets, want %d", n, len(pks))
	}
	if _, ok := auto.decs[0].(*ydDecoder); !ok || len(auto.decs) != 1 {
		t.Errorf("auto decoder locked to %T, want only *ydDecoder", auto.decs)
	}
}

func TestAutoDecoderLocksToLD19(t *testing.T) {
	auto := newAutoDecoder()
	if pks := auto.feed(ldTestPacket(0, 1100, allDist(500))); len(pks) != 1 {
		t.Fatalf("got %d packets, want 1", len(pks))
	}
	if _, ok := auto.decs[0].(*ldDecoder); !ok || len(auto.decs) != 1 {
		t.Fatalf("locked to %T, want only *ldDecoder", auto.decs)
	}
	if pks := auto.feed(ydTestPacket(10, 20, []uint16{500, 600})); len(pks) != 0 {
		t.Errorf("locked LD19 decoder accepted a YDLIDAR packet")
	}
}
