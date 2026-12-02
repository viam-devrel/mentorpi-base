package main

import (
	"errors"
	"fmt"
	"image"
	"image/draw"
	"math"
)

// Angstrong HP60C composite frame (UVC 640x642 MJPG mode). Format from the clean-room
// jcfurey/hp60c_driver docs/FRAME_FORMAT.md (Apache-2.0); see the README.
const (
	hpPrefixLen         = 2560
	hpWidth, hpHeight   = 640, 480 // colour and upright depth
	hpDepthLen          = hpWidth * hpHeight * 2
	hpTrailerLen        = 512
	hpFrameW, hpFrameH  = 640, 642 // the UVC mode that carries the composite
	hpWordJPEGLen       = 268
	hpVendor, hpProduct = "3482", "6723" // USB ids
)

type intrinsics struct{ fx, fy, cx, cy float64 }

// hpCalib is the per-unit calibration: P_colour = R·P_depth + t (mm).
type hpCalib struct {
	depth, color intrinsics
	r            [9]float64
	t            [3]float64
}

type hp60cFrame struct {
	calib    hpCalib
	jpeg     []byte // colour, 640x480
	depthRaw []byte // hpDepthLen bytes, stored rotated, 1/16 mm
}

// jpegEnd returns the index just past the JPEG that starts at start. It walks the header
// segments to SOS, then the entropy-coded data, so a stray FF D9 later in the buffer is ignored.
func jpegEnd(b []byte, start int) (int, error) {
	if start+4 > len(b) || b[start] != 0xFF || b[start+1] != 0xD8 {
		return 0, errors.New("no JPEG SOI where expected")
	}
	i := start + 2
	for {
		if i+4 > len(b) || b[i] != 0xFF {
			return 0, errors.New("malformed JPEG header")
		}
		marker := b[i+1]
		i += 2 + (int(b[i+2])<<8 | int(b[i+3]))
		if marker == 0xDA {
			break
		}
	}
	for ; i+1 < len(b); i++ {
		if b[i] != 0xFF {
			continue
		}
		switch next := b[i+1]; {
		case next == 0x00 || (next >= 0xD0 && next <= 0xD7):
			i++
		case next == 0xD9:
			return i + 2, nil
		default:
			return 0, fmt.Errorf("unexpected marker FF %02X inside JPEG scan data", next)
		}
	}
	return 0, errors.New("JPEG not terminated")
}

func f32Word(b []byte, w int) float64 { return float64(math.Float32frombits(le.Uint32(b[4*w:]))) }

// parseHP60C validates a composite buffer and slices it; it copies nothing.
func parseHP60C(b []byte) (hp60cFrame, error) {
	if len(b) < hpPrefixLen+hpDepthLen+hpTrailerLen {
		return hp60cFrame{}, fmt.Errorf("buffer too short: %d bytes", len(b))
	}
	end, err := jpegEnd(b, hpPrefixLen)
	if err != nil {
		return hp60cFrame{}, err
	}
	n := end - hpPrefixLen
	if declared := int(le.Uint32(b[4*hpWordJPEGLen:])); declared != n {
		return hp60cFrame{}, fmt.Errorf("JPEG is %d bytes but the header says %d", n, declared)
	}
	if end+hpDepthLen+hpTrailerLen > len(b) {
		return hp60cFrame{}, errors.New("buffer ends inside the depth block")
	}
	var c hpCalib
	c.depth = intrinsics{f32Word(b, 2), f32Word(b, 3), f32Word(b, 4), f32Word(b, 5)}
	c.color = intrinsics{f32Word(b, 11), f32Word(b, 12), f32Word(b, 13), f32Word(b, 14)}
	for k := range c.r {
		c.r[k] = f32Word(b, 20+k)
	}
	for k := range c.t {
		c.t[k] = f32Word(b, 29+k)
	}
	vals := append([]float64{c.depth.fx, c.depth.fy, c.depth.cx, c.depth.cy, c.color.fx, c.color.fy, c.color.cx, c.color.cy}, c.r[:]...)
	vals = append(vals, c.t[:]...)
	for _, v := range vals {
		if math.IsNaN(v) || math.IsInf(v, 0) {
			return hp60cFrame{}, errors.New("calibration block missing or invalid")
		}
	}
	if !(c.depth.fx > 0 && c.depth.fy > 0 && c.color.fx > 0 && c.color.fy > 0) {
		return hp60cFrame{}, errors.New("calibration block missing or invalid")
	}
	return hp60cFrame{calib: c, jpeg: b[hpPrefixLen:end], depthRaw: b[end : end+hpDepthLen]}, nil
}

// depthMM rotates the stored 640x480 (rows x cols) depth upright and converts 1/16 mm to mm.
// Upright (r, c) is stored at (639 − c, r).
func depthMM(raw []byte) []uint16 {
	out := make([]uint16, hpWidth*hpHeight)
	for c := 0; c < hpWidth; c++ {
		for r := 0; r < hpHeight; r++ {
			o := 2 * ((hpWidth-1-c)*hpHeight + r)
			v := uint32(raw[o]) | uint32(raw[o+1])<<8
			out[r*hpWidth+c] = uint16((v + 8) >> 4)
		}
	}
	return out
}

// hpPoint is a point in the colour optical frame (mm) and the colour pixel it projects to.
type hpPoint struct {
	x, y, z float64
	u, v    int
}

// register maps upright depth (mm) into the colour camera. Each depth pixel fills its whole
// footprint on the denser colour grid, nearest surface winning; 0 = no value. With withPoints it
// also returns one point per kept depth pixel whose centre lands inside the colour image.
func register(depth []uint16, c hpCalib, withPoints bool) ([]uint16, []hpPoint) {
	out := make([]uint16, hpWidth*hpHeight)
	var pts []hpPoint
	if withPoints {
		n := 0
		for _, z := range depth {
			if z != 0 {
				n++
			}
		}
		pts = make([]hpPoint, 0, n)
	}
	d, k, R, t := c.depth, c.color, c.r, c.t
	sx, sy := 0.5*k.fx/d.fx, 0.5*k.fy/d.fy
	for v := 0; v < hpHeight; v++ {
		ry := (float64(v) - d.cy) / d.fy
		for u := 0; u < hpWidth; u++ {
			z := depth[v*hpWidth+u]
			if z == 0 {
				continue
			}
			Z := float64(z)
			px, py := (float64(u)-d.cx)/d.fx*Z, ry*Z
			// float64(...) around each product stops arm64 fusing multiply-adds, so every
			// architecture rounds the same way (footprint edges sit on pixel centres).
			xc := float64(R[0]*px) + float64(R[1]*py) + float64(R[2]*Z) + t[0]
			yc := float64(R[3]*px) + float64(R[4]*py) + float64(R[5]*Z) + t[1]
			zc := float64(R[6]*px) + float64(R[7]*py) + float64(R[8]*Z) + t[2]
			if !(zc >= 0.5 && zc < 65535.5) {
				continue
			}
			uf, vf := float64(xc/zc*k.fx)+k.cx, float64(yc/zc*k.fy)+k.cy
			if withPoints {
				if uf > -0.5 && uf < hpWidth-0.5 && vf > -0.5 && vf < hpHeight-0.5 {
					pts = append(pts, hpPoint{xc, yc, zc, int(math.Round(uf)), int(math.Round(vf))})
				}
			}
			// Footprints tile edge to edge, so an edge often lands exactly on a pixel centre; the
			// 1e-6 px margin keeps rounding from dropping that centre and leaving a gap column.
			hx, hy := sx*Z/zc+1e-6, sy*Z/zc+1e-6
			c0, c1 := math.Max(math.Ceil(uf-hx), 0), math.Min(math.Floor(uf+hx), hpWidth-1)
			r0, r1 := math.Max(math.Ceil(vf-hy), 0), math.Min(math.Floor(vf+hy), hpHeight-1)
			if !(c0 <= c1 && r0 <= r1) {
				continue
			}
			zv := uint16(zc + 0.5)
			for r := int(r0); r <= int(r1); r++ {
				row := out[r*hpWidth:]
				for col := int(c0); col <= int(c1); col++ {
					if row[col] == 0 || zv < row[col] {
						row[col] = zv
					}
				}
			}
		}
	}
	return out, pts
}

// flipVertical mirrors a decoded image top to bottom. The HP60C's images are vertically flipped
// (on the M1 a can's label read upside down, and still backwards after a 180° rotation), so the
// colour output is flipped. Depth is already upright. The JPEG decoder gives *image.YCbCr; its
// planes are flipped directly (exact for 4:2:2 and 4:2:0 when the height is even, which 480 is).
func flipVertical(src image.Image) image.Image {
	b := src.Bounds()
	w, h := b.Dx(), b.Dy()
	if y, ok := src.(*image.YCbCr); ok {
		dst := image.NewYCbCr(image.Rect(0, 0, w, h), y.SubsampleRatio)
		for py := 0; py < h; py++ {
			for px := 0; px < w; px++ {
				sx, sy := b.Min.X+px, b.Min.Y+h-1-py
				dst.Y[dst.YOffset(px, py)] = y.Y[y.YOffset(sx, sy)]
				di, si := dst.COffset(px, py), y.COffset(sx, sy)
				dst.Cb[di], dst.Cr[di] = y.Cb[si], y.Cr[si]
			}
		}
		return dst
	}
	rgba := image.NewRGBA(image.Rect(0, 0, w, h))
	draw.Draw(rgba, rgba.Bounds(), src, b.Min, draw.Src)
	dst := image.NewRGBA(rgba.Bounds())
	for py := 0; py < h; py++ {
		copy(dst.Pix[dst.PixOffset(0, py):][:4*w], rgba.Pix[rgba.PixOffset(0, h-1-py):][:4*w])
	}
	return dst
}
