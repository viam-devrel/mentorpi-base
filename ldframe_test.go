package main

import (
	"encoding/binary"
	"testing"
)

// ldTestPacket builds a valid LD19 packet. Angles in 0.01°.
func ldTestPacket(start, end uint16, dists [12]uint16) []byte {
	p := make([]byte, ldPacketLen)
	p[0], p[1] = ldHeader, ldVerLen
	binary.LittleEndian.PutUint16(p[2:], 3600)
	binary.LittleEndian.PutUint16(p[4:], start)
	for i, d := range dists {
		binary.LittleEndian.PutUint16(p[6+3*i:], d)
		p[8+3*i] = 200
	}
	binary.LittleEndian.PutUint16(p[42:], end)
	binary.LittleEndian.PutUint16(p[44:], 1234)
	p[46] = ldCRC(p[:46])
	return p
}

func allDist(d uint16) (out [12]uint16) {
	for i := range out {
		out[i] = d
	}
	return out
}

func TestLDCRCMatchesReferenceTable(t *testing.T) {
	// Entries of CrcTable in ldlidar_stl_ros2 lipkg.cpp (MIT).
	for i, want := range map[int]byte{0: 0x00, 1: 0x4d, 2: 0x9a, 128: 0x7c, 254: 0xe5, 255: 0xa8} {
		if got := ldCRCTable[i]; got != want {
			t.Errorf("table[%d] = %#x, want %#x", i, got, want)
		}
	}
}

func TestLDDecodePacket(t *testing.T) {
	d := allDist(1000)
	d[1] = 0 // no return
	var dec ldDecoder
	pk := dec.feed(ldTestPacket(1000, 2100, d)) // 10.00° → 21.00°, step 1°
	if len(pk) != 1 {
		t.Fatalf("%d packets", len(pk))
	}
	if pk[0].start != 10 || len(pk[0].points) != 11 {
		t.Fatalf("start %v, %d points", pk[0].start, len(pk[0].points))
	}
	if p := pk[0].points[1]; !near(p.angle, 12) || p.distMM != 1000 { // index 1 dropped, so this is point 2
		t.Errorf("point %+v", p)
	}
}

func TestLDAngleWrapsPast360(t *testing.T) {
	var dec ldDecoder
	pk := dec.feed(ldTestPacket(35500, 600, allDist(500))) // 355° → 6°, step 1°
	if len(pk) != 1 {
		t.Fatal("no packet")
	}
	pts := pk[0].points
	if !near(pts[5].angle, 0) || !near(pts[11].angle, 6) {
		t.Errorf("angles %v, %v; want 0, 6", pts[5].angle, pts[11].angle)
	}
}

func TestLDResyncAndBadCRC(t *testing.T) {
	bad := ldTestPacket(0, 1100, allDist(700))
	bad[10] ^= 0xff
	good := ldTestPacket(1200, 2300, allDist(800))
	stream := append(append([]byte{0x00, 0x54, 0x13, 0x2c}, bad...), good...)
	var dec ldDecoder
	var got []ldPacket
	for i := 0; i < len(stream); i += 3 { // split anywhere, including inside the header
		end := min(i+3, len(stream))
		got = append(got, dec.feed(stream[i:end])...)
	}
	if len(got) != 1 || got[0].start != 12 {
		t.Fatalf("got %+v, want only the good packet", got)
	}
}

// Golden CRCs computed independently from the reference driver's CrcTable.
func TestLDCRCGolden(t *testing.T) {
	if got := ldTestPacket(1000, 2100, allDist(1000))[46]; got != 0x98 {
		t.Errorf("crc = %#x, want 0x98", got)
	}
	if got := ldTestPacket(35500, 600, allDist(500))[46]; got != 0x25 {
		t.Errorf("crc = %#x, want 0x25", got)
	}
}

func TestLDChunkedFalseHeaderResync(t *testing.T) {
	stream := append([]byte{0x54, 0x2C, 0x01}, ldTestPacket(1200, 2300, allDist(800))...)
	for n := 1; n <= 50; n++ {
		var dec ldDecoder
		var got []ldPacket
		for i := 0; i < len(stream); i += n {
			got = append(got, dec.feed(stream[i:min(i+n, len(stream))])...)
		}
		if len(got) != 1 || got[0].start != 12 {
			t.Fatalf("chunk %d: got %+v, want one good packet", n, got)
		}
	}
}
