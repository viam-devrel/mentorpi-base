package main

import (
	"bytes"
	"encoding/binary"
	"math"
)

// YDLIDAR triangle-protocol packet with 8-bit intensity (T-mini Plus/Pro); reference:
// YDLIDAR/YDLidar-SDK src/YDlidarDriver.cpp. Little-endian:
//
//	AA 55 | CT | LSN | FSA u16 | LSA u16 | CS u16 | LSN × (intensity u8, distance u16)
//
// Angles are (x>>1)/64 degrees, clockwise, bit 0 a check bit. Distance is in ¼ mm with the low
// two bits as flags. CS is the XOR of the header and sample words. The T-mini gets no
// second-stage angle correction (the SDK skips it for isTminiLidar).
var (
	ydStartScan = []byte{0xA5, 0x60}
	ydStopScan  = []byte{0xA5, 0x65}
)

const (
	ydHeaderLen = 10
	ydSampleLen = 3
)

func ydChecksum(p []byte, lsn int) uint16 {
	cs := uint16(0x55AA) ^ binary.LittleEndian.Uint16(p[2:]) ^ binary.LittleEndian.Uint16(p[4:]) ^ binary.LittleEndian.Uint16(p[6:])
	for k := 0; k < lsn; k++ {
		s := p[ydHeaderLen+ydSampleLen*k:]
		cs ^= uint16(s[0]) ^ binary.LittleEndian.Uint16(s[1:])
	}
	return cs
}

// parseYDPacket decodes a checksummed packet; points are spread evenly from FSA to LSA across
// the 360° wrap.
func parseYDPacket(p []byte, lsn int) ldPacket {
	fsa := float64(binary.LittleEndian.Uint16(p[4:])>>1) / 64
	lsa := float64(binary.LittleEndian.Uint16(p[6:])>>1) / 64
	step := 0.0
	if lsn > 1 {
		step = math.Mod(lsa-fsa+360, 360) / float64(lsn-1)
	}
	pk := ldPacket{start: fsa}
	for k := 0; k < lsn; k++ {
		d := binary.LittleEndian.Uint16(p[ydHeaderLen+ydSampleLen*k+1:]) >> 2
		if d == 0 {
			continue
		}
		pk.points = append(pk.points, ldPoint{angle: math.Mod(fsa+float64(k)*step, 360), distMM: d})
	}
	return pk
}

// ydDecoder turns a byte stream into packets, resyncing on AA 55 and dropping bad checksums.
type ydDecoder struct{ buf []byte }

func (d *ydDecoder) feed(b []byte) []ldPacket {
	d.buf = append(d.buf, b...)
	var out []ldPacket
	for {
		i := bytes.Index(d.buf, []byte{0xAA, 0x55})
		if i < 0 {
			if n := len(d.buf); n > 0 && d.buf[n-1] == 0xAA {
				d.buf = d.buf[n-1:]
			} else {
				d.buf = d.buf[:0]
			}
			return out
		}
		d.buf = d.buf[i:]
		if len(d.buf) < ydHeaderLen {
			return out
		}
		lsn := int(d.buf[3])
		n := ydHeaderLen + ydSampleLen*lsn
		if len(d.buf) < n {
			return out
		}
		p := d.buf[:n]
		if p[4]&1 == 1 && p[6]&1 == 1 && ydChecksum(p, lsn) == binary.LittleEndian.Uint16(p[8:]) {
			out = append(out, parseYDPacket(p, lsn))
			d.buf = d.buf[n:]
		} else {
			d.buf = d.buf[1:]
		}
	}
}

type packetDecoder interface{ feed([]byte) []ldPacket }

// autoDecoder runs the LD19 and YDLIDAR decoders side by side and keeps the first to produce a
// checksummed packet. A false lock needs a stray header that also passes the other protocol's
// check in the first few milliseconds of data.
type autoDecoder struct{ decs []packetDecoder }

func newAutoDecoder() *autoDecoder {
	return &autoDecoder{decs: []packetDecoder{&ldDecoder{}, &ydDecoder{}}}
}

func (a *autoDecoder) feed(b []byte) []ldPacket {
	for _, d := range a.decs {
		if pks := d.feed(b); len(pks) > 0 {
			a.decs = []packetDecoder{d}
			return pks
		}
	}
	return nil
}
