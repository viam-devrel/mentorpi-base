//go:build !linux

package main

import "errors"

func openFrameSource(string) (frameSource, string, error) {
	return nil, "", errors.New("the depth camera needs Linux (V4L2)")
}
