//go:build !box2d_fixed

package b2_test

import (
	"math"
	"testing"

	"github.com/dhannyell/box2d-go"
)

func qBits(q b2.Q) uint64 {
	return uint64(math.Float32bits(float32(b2.QToFloat64(q))))
}

// qUlps returns n float32 ulps at one.
func qUlps(n int64) b2.Q {
	return b2.QMustParse("1.1920929e-7").Mul(b2.QFromInt(int(n)))
}

// withinQ reports whether a and b differ by at most limit.
func withinQ(a, b, limit b2.Q) bool {
	return !limit.Less(a.Sub(b).Abs())
}

// Float mode has no saturation; a later step may add a NaN check.
func resetSaturationCount() {}

func saturationCount() uint64 { return 0 }

const (
	shapeDistanceWitness uint64 = 13785257025705437457 // v3.2: outputs in frame A
	timeOfImpactWitness  uint64 = 14841800280018974121
)

// TestIsValidRayRejectsANaNOrigin keeps the float-only invalid scalar case.
func TestIsValidRayRejectsANaNOrigin(t *testing.T) {
	input := ray(pt("0", "0"), pt("1", "0"))
	input.Origin = b2.Vec2{X: b2.QFromFloat64(math.NaN()), Y: b2.QZero()}
	if b2.IsValidRay(&input) {
		t.Error("IsValidRay accepts a NaN origin")
	}
}
