package main

import (
	"encoding/binary"
	"math"
)

// Function codes from Hiwonder's ros_robot_controller_sdk.py (PacketFunction).
const (
	funcSys      byte = 0
	funcMotor    byte = 3
	funcPWMServo byte = 4
	funcIMU      byte = 7
	funcNone     byte = 12 // first invalid code; decoder rejects >= this
)

// crc8Table is copied verbatim from the SDK (Dallas/Maxim CRC-8, reflected poly 0x8C).
var crc8Table = [256]byte{
	0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,
	157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,
	35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,
	190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,
	70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,
	219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,
	101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,
	248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,
	140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,
	17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
	175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,
	50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
	202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,
	87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,
	233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,
	116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53,
}

func crc8(b []byte) byte {
	var c byte
	for _, x := range b {
		c = crc8Table[c^x]
	}
	return c
}

// encode builds AA 55 | fn | len | data | crc8(fn, len, data). len(data) must be <= 255.
func encode(fn byte, data []byte) []byte {
	buf := make([]byte, 0, len(data)+5)
	buf = append(buf, 0xAA, 0x55, fn, byte(len(data)))
	buf = append(buf, data...)
	return append(buf, crc8(buf[2:]))
}

// motorPayload: 01, count, then per motor (index = id-1, float32 rev/s). Always all four motors.
func motorPayload(rps [4]float64) []byte {
	data := []byte{0x01, 4}
	for i, s := range rps {
		data = append(data, byte(i))
		data = binary.LittleEndian.AppendUint32(data, math.Float32bits(float32(s)))
	}
	return data
}

// servoDurationMs matches Hiwonder's 0.02 s for steering updates.
const servoDurationMs = 20

// servoPayload: 01, duration u16, count=1, id, pulse u16 (µs).
func servoPayload(id byte, pulseUs, durationMs uint16) []byte {
	data := []byte{0x01}
	data = binary.LittleEndian.AppendUint16(data, durationMs)
	data = append(data, 1, id)
	return binary.LittleEndian.AppendUint16(data, pulseUs)
}

type frame struct {
	fn   byte
	data []byte
}

const (
	stStart1 = iota
	stStart2
	stFunc
	stLen
	stData
	stCRC
)

// decoder is a byte-at-a-time state machine mirroring the SDK's recv_task.
type decoder struct {
	state int
	fn    byte
	n     int
	data  []byte
}

// feed consumes one byte and returns a frame when one completes with a valid CRC.
func (d *decoder) feed(b byte) (frame, bool) {
	switch d.state {
	case stStart1:
		if b == 0xAA {
			d.state = stStart2
		}
	case stStart2:
		if b == 0x55 {
			d.state = stFunc
		} else if b != 0xAA { // AA AA 55: the second AA may start the real frame
			d.state = stStart1
		}
	case stFunc:
		if b < funcNone {
			d.fn, d.state = b, stLen
		} else {
			d.state = stStart1
		}
	case stLen:
		d.n, d.data = int(b), make([]byte, 0, int(b))
		if d.n == 0 {
			d.state = stCRC
		} else {
			d.state = stData
		}
	case stData:
		d.data = append(d.data, b)
		if len(d.data) >= d.n {
			d.state = stCRC
		}
	case stCRC:
		d.state = stStart1
		hdr := []byte{d.fn, byte(d.n)}
		if crc8(append(hdr, d.data...)) == b {
			return frame{fn: d.fn, data: d.data}, true
		}
	}
	return frame{}, false
}
