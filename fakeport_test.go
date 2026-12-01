package main

import (
	"bytes"
	"encoding/binary"
	"encoding/hex"
	"encoding/json"
	"io"
	"math"
	"os"
	"sync"
	"sync/atomic"
	"testing"
	"time"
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

// fakePort stands in for /dev/rrc. Tests push board frames with send; the module's writes are recorded.
type fakePort struct {
	r      *io.PipeReader
	w      *io.PipeWriter
	mu     sync.Mutex
	out    bytes.Buffer
	closed atomic.Bool
}

func newFakePort() *fakePort {
	r, w := io.Pipe()
	return &fakePort{r: r, w: w}
}

func (f *fakePort) Read(p []byte) (int, error) { return f.r.Read(p) }

func (f *fakePort) Write(p []byte) (int, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.out.Write(p)
}

func (f *fakePort) Close() error {
	f.closed.Store(true)
	return f.r.Close()
}

func (f *fakePort) send(t *testing.T, b []byte) {
	t.Helper()
	if _, err := f.w.Write(b); err != nil {
		t.Fatal(err)
	}
}

// written returns every frame the module has written so far.
func (f *fakePort) written() []frame {
	f.mu.Lock()
	defer f.mu.Unlock()
	return decodeAll(f.out.Bytes())
}

func (f *fakePort) lastMotor(t *testing.T) [4]float32 {
	t.Helper()
	fs := f.written()
	for i := len(fs) - 1; i >= 0; i-- {
		if fs[i].fn == funcMotor {
			var v [4]float32
			for m := 0; m < 4; m++ {
				v[m] = math.Float32frombits(binary.LittleEndian.Uint32(fs[i].data[2+m*5+1:]))
			}
			return v
		}
	}
	t.Fatal("no motor frame written")
	return [4]float32{}
}

// useFakePorts makes acquire open fresh fakePorts with no settle delay. It returns a func
// reporting how many ports were opened and the most recent one.
func useFakePorts(t *testing.T) func() (int, *fakePort) {
	var mu sync.Mutex
	var opened int
	var last *fakePort
	oldOpen, oldDelay := openPort, settleDelay
	openPort = func(string) (io.ReadWriteCloser, error) {
		mu.Lock()
		defer mu.Unlock()
		opened++
		last = newFakePort()
		return last, nil
	}
	settleDelay = 0
	t.Cleanup(func() {
		openPort, settleDelay = oldOpen, oldDelay
		registryMu.Lock()
		registry = map[string]*conn{}
		registryMu.Unlock()
	})
	return func() (int, *fakePort) {
		mu.Lock()
		defer mu.Unlock()
		return opened, last
	}
}

// eventually polls cond for up to 1 s.
func eventually(t *testing.T, cond func() bool) {
	t.Helper()
	for deadline := time.Now().Add(time.Second); time.Now().Before(deadline); time.Sleep(5 * time.Millisecond) {
		if cond() {
			return
		}
	}
	t.Fatal("condition not met within 1s")
}
