package main

import (
	"bytes"
	"encoding/binary"
	"math"
)

// LD19 (LDROBOT) packet; reference: ldrobotSensorTeam/ldlidar_stl_ros2 (MIT).
const (
	ldHeader    = 0x54
	ldVerLen    = 0x2C
	ldPoints    = 12
	ldPacketLen = 47
)

// ldCRCTable is CRC-8, polynomial 0x4D, MSB first; identical to the reference driver's CrcTable.
var ldCRCTable = func() (t [256]byte) {
	for i := range t {
		c := byte(i)
		for k := 0; k < 8; k++ {
			if c&0x80 != 0 {
				c = c<<1 ^ 0x4D
			} else {
				c <<= 1
			}
		}
		t[i] = c
	}
	return t
}()

func ldCRC(b []byte) byte {
	var c byte
	for _, x := range b {
		c = ldCRCTable[c^x]
	}
	return c
}

// ldPoint is one return: angle in degrees clockwise from the lidar's 0° mark, [0, 360).
type ldPoint struct {
	angle  float64
	distMM uint16
}

type ldPacket struct {
	start  float64   // degrees
	points []ldPoint // distance-0 (no return) points dropped
}

// parseLDPacket decodes a CRC-checked 47-byte packet. Point angles are spread evenly from start
// to end, across the 360° wrap.
func parseLDPacket(p []byte) ldPacket {
	start := binary.LittleEndian.Uint16(p[4:])
	end := binary.LittleEndian.Uint16(p[42:])
	// Deliberately float: the reference truncates diff/11 in integers (~0.1° error by point 11).
	step := float64((uint32(end)+36000-uint32(start))%36000) / 100 / (ldPoints - 1)
	pk := ldPacket{start: float64(start) / 100}
	for i := 0; i < ldPoints; i++ {
		d := binary.LittleEndian.Uint16(p[6+3*i:])
		if d == 0 {
			continue
		}
		pk.points = append(pk.points, ldPoint{angle: math.Mod(pk.start+float64(i)*step, 360), distMM: d})
	}
	return pk
}

// ldDecoder turns a byte stream into packets, resyncing on 54 2C and dropping bad CRCs.
type ldDecoder struct{ buf []byte }

func (d *ldDecoder) feed(b []byte) []ldPacket {
	d.buf = append(d.buf, b...)
	var out []ldPacket
	for {
		i := bytes.Index(d.buf, []byte{ldHeader, ldVerLen})
		if i < 0 {
			if n := len(d.buf); n > 0 && d.buf[n-1] == ldHeader {
				d.buf = d.buf[n-1:] // header may continue in the next read
			} else {
				d.buf = d.buf[:0]
			}
			return out
		}
		d.buf = d.buf[i:]
		if len(d.buf) < ldPacketLen {
			return out
		}
		if pkt := d.buf[:ldPacketLen]; ldCRC(pkt[:ldPacketLen-1]) == pkt[ldPacketLen-1] {
			out = append(out, parseLDPacket(pkt))
			d.buf = d.buf[ldPacketLen:]
		} else {
			d.buf = d.buf[1:]
		}
	}
}
