//go:build (amd64 || arm64) && !purego

package cpu

// Pause is one idle turn of a spin loop: PAUSE on amd64, YIELD on arm64,
// nothing elsewhere.
func Pause()
