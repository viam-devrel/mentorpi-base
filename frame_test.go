package main

import (
	"bytes"
	"testing"
)

func TestEncodeMatchesHiwonder(t *testing.T) {
	cases := map[string][]byte{
		"motor_mixed": encode(funcMotor, motorPayload([4]float64{-0.6, -0.6, 0.6, 0.6})),
		"motor_zero":  encode(funcMotor, motorPayload([4]float64{})),
		"servo3_1500": encode(funcPWMServo, servoPayload(3, 1500, servoDurationMs)),
		"servo3_1944": encode(funcPWMServo, servoPayload(3, 1944, servoDurationMs)),
	}
	for name, got := range cases {
		if want := goldenFrame(t, name); !bytes.Equal(got, want) {
			t.Errorf("%s:\n got % x\nwant % x", name, got, want)
		}
	}
}

func decodeAll(b []byte) []frame {
	var d decoder
	var out []frame
	for _, x := range b {
		if f, ok := d.feed(x); ok {
			out = append(out, f)
		}
	}
	return out
}

func TestDecodeGoldenFrames(t *testing.T) {
	for _, name := range []string{"imu", "sys_battery", "motor_mixed", "servo3_1500"} {
		raw := goldenFrame(t, name)
		got := decodeAll(raw)
		if len(got) != 1 || got[0].fn != raw[2] || !bytes.Equal(got[0].data, raw[4:len(raw)-1]) {
			t.Errorf("%s: decoded %+v from % x", name, got, raw)
		}
	}
}

func TestDecodeDropsBadCRCAndResyncs(t *testing.T) {
	good := goldenFrame(t, "sys_battery")
	bad := append([]byte(nil), good...)
	bad[len(bad)-1] ^= 0xFF
	stream := append(append(append([]byte{0x00, 0xAA, 0x13, 0x55}, bad...), 0xAA), good...)
	got := decodeAll(stream)
	if len(got) != 1 || got[0].fn != funcSys {
		t.Fatalf("want exactly the good SYS frame, got %+v", got)
	}
}

func TestDecodeRejectsUnknownFunc(t *testing.T) {
	// func 12 (NONE) and above reset the decoder, like Hiwonder's recv_task.
	if got := decodeAll([]byte{0xAA, 0x55, 0x0C, 0x00, crc8([]byte{0x0C, 0x00})}); len(got) != 0 {
		t.Fatalf("got %+v", got)
	}
}

func TestDecodeZeroLengthFrame(t *testing.T) {
	got := decodeAll(encode(funcSys, nil))
	if len(got) != 1 || got[0].fn != funcSys || len(got[0].data) != 0 {
		t.Fatalf("got %+v", got)
	}
}
