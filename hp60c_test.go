package main

import (
	"bytes"
	"errors"
	"image"
	"image/color"
	"image/jpeg"
	"math"
	"os"
	"sort"
	"strings"
	"testing"
)

func eye() [9]float64 { return [9]float64{1, 0, 0, 0, 1, 0, 0, 0, 1} }

func testCalib(df, cf float64) hpCalib {
	return hpCalib{
		depth: intrinsics{df, df, 320, 240},
		color: intrinsics{cf, cf, 320, 240},
		r:     eye(),
	}
}

func solidJPEG(t *testing.T, c color.Color) []byte { return halvesJPEG(t, c, c) }

// bandsJPEG is top on the top half (y < 240) and bottom on the bottom half.
func bandsJPEG(t *testing.T, top, bottom color.Color) []byte {
	t.Helper()
	img := image.NewRGBA(image.Rect(0, 0, hpWidth, hpHeight))
	for y := 0; y < hpHeight; y++ {
		for x := 0; x < hpWidth; x++ {
			if y < hpHeight/2 {
				img.Set(x, y, top)
			} else {
				img.Set(x, y, bottom)
			}
		}
	}
	var b bytes.Buffer
	if err := jpeg.Encode(&b, img, &jpeg.Options{Quality: 90}); err != nil {
		t.Fatal(err)
	}
	return b.Bytes()
}

// halvesJPEG is left on the left half (x < 320) and right on the right half.
func halvesJPEG(t *testing.T, left, right color.Color) []byte {
	t.Helper()
	img := image.NewRGBA(image.Rect(0, 0, hpWidth, hpHeight))
	for y := 0; y < hpHeight; y++ {
		for x := 0; x < hpWidth; x++ {
			if x < hpWidth/2 {
				img.Set(x, y, left)
			} else {
				img.Set(x, y, right)
			}
		}
	}
	var b bytes.Buffer
	if err := jpeg.Encode(&b, img, &jpeg.Options{Quality: 90}); err != nil {
		t.Fatal(err)
	}
	return b.Bytes()
}

// buildHP60C assembles a composite frame. depthAt gives upright millimetres (≤ 4095).
func buildHP60C(t *testing.T, c hpCalib, jpg []byte, depthAt func(r, c int) uint16) []byte {
	t.Helper()
	prefix := make([]byte, hpPrefixLen)
	putF := func(w int, v float64) { le.PutUint32(prefix[4*w:], math.Float32bits(float32(v))) }
	for i, v := range []float64{c.depth.fx, c.depth.fy, c.depth.cx, c.depth.cy} {
		putF(2+i, v)
	}
	for i, v := range []float64{c.color.fx, c.color.fy, c.color.cx, c.color.cy} {
		putF(11+i, v)
	}
	for i, v := range c.r {
		putF(20+i, v)
	}
	for i, v := range c.t {
		putF(29+i, v)
	}
	le.PutUint32(prefix[4*268:], uint32(len(jpg)))
	depth := make([]byte, hpDepthLen)
	for r := 0; r < hpHeight; r++ {
		for col := 0; col < hpWidth; col++ {
			le.PutUint16(depth[2*((hpWidth-1-col)*hpHeight+r):], depthAt(r, col)*16)
		}
	}
	out := append(append(append(prefix, jpg...), depth...), make([]byte, hpTrailerLen)...)
	return out
}

func flat(mm uint16) func(int, int) uint16 { return func(int, int) uint16 { return mm } }

func TestJPEGEnd(t *testing.T) {
	// SOI, SOS with an empty header, scan data with stuffing and a restart marker, EOI, then a
	// stray FF D9 as depth bytes would contain.
	scan := []byte{0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x02, 0x12, 0xFF, 0x00, 0x34, 0xFF, 0xD3, 0x56, 0xFF, 0xD9}
	buf := append(append([]byte{}, scan...), 0x01, 0xFF, 0xD9, 0x02)
	if end, err := jpegEnd(buf, 0); err != nil || end != len(scan) {
		t.Fatalf("jpegEnd = %d, %v; want %d", end, err, len(scan))
	}
	full := solidJPEG(t, color.RGBA{10, 200, 30, 255})
	if end, err := jpegEnd(full, 0); err != nil || end != len(full) {
		t.Fatalf("encoder JPEG: end %d, %v; want %d", end, err, len(full))
	}
	for name, b := range map[string][]byte{
		"no SOI":       {0x00, 0xD8, 0xFF, 0xDA, 0x00, 0x02, 0xFF, 0xD9},
		"unterminated": {0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x02, 0x12, 0x34},
		"stray marker": {0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x02, 0x12, 0xFF, 0xC4, 0xFF, 0xD9},
	} {
		if _, err := jpegEnd(b, 0); err == nil {
			t.Errorf("%s: want error", name)
		}
	}
}

func TestParseHP60C(t *testing.T) {
	c := testCalib(443.5, 590.25)
	c.t = [3]float64{-12, -0.25, 0}
	jpg := solidJPEG(t, color.Gray{128})
	buf := buildHP60C(t, c, jpg, flat(1000))
	f, err := parseHP60C(buf)
	if err != nil {
		t.Fatal(err)
	}
	if f.calib != c {
		t.Errorf("calib %+v, want %+v", f.calib, c)
	}
	if !bytes.Equal(f.jpeg, jpg) || len(f.depthRaw) != hpDepthLen {
		t.Errorf("slices wrong: jpeg %d bytes, depth %d", len(f.jpeg), len(f.depthRaw))
	}

	bad := append([]byte(nil), buf...)
	le.PutUint32(bad[4*268:], uint32(len(jpg)+1))
	if _, err := parseHP60C(bad); err == nil || !strings.Contains(err.Error(), "header says") {
		t.Errorf("word-268 mismatch: err %v", err)
	}
	if _, err := parseHP60C(buf[:len(buf)-1]); err == nil {
		t.Error("short buffer: want error")
	}
	nan := testCalib(443.5, 590.25)
	nan.depth.fy = math.NaN()
	if _, err := parseHP60C(buildHP60C(t, nan, jpg, flat(1000))); err == nil {
		t.Error("NaN fy: want error")
	}
	for _, cal := range []hpCalib{testCalib(0, 590), testCalib(443.5, 0)} {
		if _, err := parseHP60C(buildHP60C(t, cal, jpg, flat(1000))); err == nil {
			t.Errorf("fx %v/%v: want error", cal.depth.fx, cal.color.fx)
		}
	}
}

func TestDepthMMRotationAndRounding(t *testing.T) {
	raw := make([]byte, hpDepthLen)
	at := func(r, c int) int { return 2 * ((hpWidth-1-c)*hpHeight + r) }
	le.PutUint16(raw[at(10, 20):], 16*1000+7)
	le.PutUint16(raw[at(11, 20):], 16*1000+8)
	le.PutUint16(raw[at(12, 20):], 65535)
	d := depthMM(raw)
	for _, c := range []struct {
		r, c int
		want uint16
	}{{10, 20, 1000}, {11, 20, 1001}, {12, 20, 4096}, {0, 0, 0}} {
		if got := d[c.r*hpWidth+c.c]; got != c.want {
			t.Errorf("(%d,%d) = %d, want %d", c.r, c.c, got, c.want)
		}
	}
}

func TestRegisterIdentity(t *testing.T) {
	depth := make([]uint16, hpWidth*hpHeight)
	for i := range depth {
		depth[i] = uint16(500 + i%3000)
	}
	reg, _ := register(depth, testCalib(500, 500), false)
	for i := range depth {
		if reg[i] != depth[i] {
			t.Fatalf("pixel %d: %d, want %d", i, reg[i], depth[i])
		}
	}
}

func TestRegisterFillsDenserColourGrid(t *testing.T) {
	depth := make([]uint16, hpWidth*hpHeight)
	for i := range depth {
		depth[i] = 1000
	}
	// 450/600 tiles footprints edge to edge exactly; 440/586.35 is the bench unit's ratio.
	for _, f := range [][2]float64{{450, 600}, {440, 586.35}} {
		reg, _ := register(depth, testCalib(f[0], f[1]), false)
		filled := 0
		for _, v := range reg {
			if v != 0 {
				filled++
			}
		}
		if frac := float64(filled) / float64(len(reg)); frac < 0.999 {
			t.Errorf("f %v/%v: only %.1f%% of colour pixels filled; a flat wall should fill all of them", f[0], f[1], 100*frac)
		}
	}
}

func TestRegisterShiftZBufferAndDrop(t *testing.T) {
	c := testCalib(500, 500)
	c.t = [3]float64{-12, 0, 0}
	depth := make([]uint16, hpWidth*hpHeight)
	depth[240*hpWidth+320] = 1000
	reg, _ := register(depth, c, false)
	if reg[240*hpWidth+314] != 1000 { // −12·500/1000 = −6 px
		t.Errorf("shifted pixel = %d, want 1000 at u=314", reg[240*hpWidth+314])
	}

	// Near A (u=320, 500 mm) is scanned before far B (u=370, 1000 mm); both land on u=420, so
	// last-write-wins would keep 1000.
	c.t = [3]float64{100, 0, 0}
	depth = make([]uint16, hpWidth*hpHeight)
	depth[240*hpWidth+320] = 500
	depth[240*hpWidth+370] = 1000
	reg, _ = register(depth, c, false)
	if got := reg[240*hpWidth+420]; got != 500 {
		t.Errorf("collision kept %d, want the nearer 500", got)
	}

	c.t = [3]float64{0, 0, -2000} // everything behind the colour camera
	depth = make([]uint16, hpWidth*hpHeight)
	depth[240*hpWidth+320] = 1000
	reg, pts := register(depth, c, true)
	for _, v := range reg {
		if v != 0 {
			t.Fatal("zc < 0.5 not dropped")
		}
	}
	if len(pts) != 0 {
		t.Error("dropped pixel produced a point")
	}
}

func TestRegisterPoints(t *testing.T) {
	depth := make([]uint16, hpWidth*hpHeight)
	depth[240*hpWidth+320] = 1500
	_, pts := register(depth, testCalib(500, 600), true)
	if len(pts) != 1 {
		t.Fatalf("%d points, want 1 (the splat must not duplicate points)", len(pts))
	}
	p := pts[0]
	if p.x != 0 || p.y != 0 || p.z != 1500 || p.u != 320 || p.v != 240 {
		t.Errorf("point %+v, want (0,0,1500) at pixel (320,240)", p)
	}

	// Lands ~50 px right of the image: no point.
	c := testCalib(500, 500)
	c.t = [3]float64{100, 0, 0}
	depth = make([]uint16, hpWidth*hpHeight)
	depth[240*hpWidth+639] = 1000
	if _, pts = register(depth, c, true); len(pts) != 0 {
		t.Errorf("off-image pixel produced %d points", len(pts))
	}
}

// TestHP60CGoldenCapture replays one raw frame recorded on the M1 (spec bench step 2).
func TestHP60CGoldenCapture(t *testing.T) {
	raw, err := os.ReadFile("testdata/hp60c.bin")
	if errors.Is(err, os.ErrNotExist) {
		t.Skip("testdata/hp60c.bin not recorded yet (depth camera bench step 2)")
	}
	if err != nil {
		t.Fatal(err)
	}
	f, err := parseHP60C(raw)
	if err != nil {
		t.Fatal(err)
	}
	if fx := f.calib.color.fx; fx < 400 || fx > 800 {
		t.Errorf("colour fx %v, want 400–800", fx)
	}
	img, err := jpeg.Decode(bytes.NewReader(f.jpeg))
	if err != nil || img.Bounds().Dx() != hpWidth || img.Bounds().Dy() != hpHeight {
		t.Fatalf("JPEG: %v, bounds %v", err, img.Bounds())
	}
	d := depthMM(f.depthRaw)
	var nz []int
	for _, v := range d {
		if v != 0 {
			nz = append(nz, int(v))
		}
	}
	if frac := float64(len(nz)) / float64(len(d)); frac < 0.30 {
		t.Fatalf("%.0f%% non-zero depth, want ≥ 30%%", 100*frac)
	}
	med := median(nz)
	if med < 300 || med > 4000 {
		t.Errorf("median depth %d mm, want 300–4000", med)
	}
	reg, _ := register(d, f.calib, false)
	filled := 0
	for _, v := range reg {
		if v != 0 {
			filled++
		}
	}
	// Coverage depends on the scene, so compare with the raw depth's own coverage: registration
	// should neither lose valid depth nor leave holes between samples (the bench frame gave
	// 36.5% raw and 35.2% registered; centre-only projection would give about half).
	rawFrac, regFrac := float64(len(nz))/float64(len(d)), float64(filled)/float64(len(reg))
	if regFrac < 0.8*rawFrac {
		t.Errorf("registered depth %.1f%% filled vs %.1f%% raw, want ≥ 80%% of raw", 100*regFrac, 100*rawFrac)
	}
}

func median(v []int) int {
	s := append([]int(nil), v...)
	sort.Ints(s)
	return s[len(s)/2]
}

// The HP60C's JPEG is YCbCr 4:2:2; Go's encoder (used by the other tests) writes 4:2:0.
func TestFlipVerticalYCbCr422(t *testing.T) {
	src := image.NewYCbCr(image.Rect(0, 0, 8, 4), image.YCbCrSubsampleRatio422)
	for y := 0; y < 4; y++ {
		for x := 0; x < 8; x++ {
			src.Y[src.YOffset(x, y)] = uint8(10*y + x)
			ci := src.COffset(x, y)
			src.Cb[ci], src.Cr[ci] = uint8(100+10*y+x/2), uint8(200+10*y+x/2)
		}
	}
	dst, ok := flipVertical(src).(*image.YCbCr)
	if !ok || dst.SubsampleRatio != image.YCbCrSubsampleRatio422 {
		t.Fatalf("got %T", flipVertical(src))
	}
	for y := 0; y < 4; y++ {
		for x := 0; x < 8; x++ {
			sx, sy := x, 3-y
			if g, w := dst.Y[dst.YOffset(x, y)], src.Y[src.YOffset(sx, sy)]; g != w {
				t.Fatalf("Y(%d,%d) = %d, want %d", x, y, g, w)
			}
			di, si := dst.COffset(x, y), src.COffset(sx, sy)
			if dst.Cb[di] != src.Cb[si] || dst.Cr[di] != src.Cr[si] {
				t.Fatalf("chroma(%d,%d) = %d/%d, want %d/%d", x, y, dst.Cb[di], dst.Cr[di], src.Cb[si], src.Cr[si])
			}
		}
	}
}
