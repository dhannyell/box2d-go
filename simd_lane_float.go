//go:build box2d_simd && !box2d_fixed

package b2

import "unsafe"

// The float lane paths share these element types and conversions; each path
// adds its own laneW.

// laneScalar is the element type the lane loads and stores.
type laneScalar = float32

// laneScalarFromQ converts a scalar-mode value to a lane element.
func laneScalarFromQ(q Q) laneScalar { return q.v }

// laneScalarToQ converts a lane element back to a scalar-mode value.
func laneScalarToQ(s laneScalar) Q { return Q{v: s} }

// accScalar is the element type the accumulator stores.
type accScalar = laneScalar

// accScalarToQ converts an accumulator element back to a scalar-mode value.
func accScalarToQ(s accScalar) Q { return laneScalarToQ(s) }

// signedZeroSurvives is true because float lanes keep a sign on zero:
// skipping a block that only adds zero could change a stored bit.
const signedZeroSurvives = true

// accW is the accumulation lane; on the float paths it is the same type as laneW.
type accW = laneW

// vec2W stores two wide vectors.
type vec2W struct {
	x, y laneW
}

// rotW stores a wide cosine and sine pair.
type rotW struct {
	c, s laneW
}

// Float lanes have no overflow check to skip, so the bounded forms are the
// plain ones.

// AddBounded returns the accumulator sum.
func (a accW) AddBounded(b accW) accW { return a.Add(b) }

// SubBounded returns the accumulator difference.
func (a accW) SubBounded(b accW) accW { return a.Sub(b) }

// rollingBoundW returns the rolling resistance bound rr·total per lane.
func rollingBoundW(rr laneW, total accW) laneW { return rr.Mul(total) }

// laneDivPositive returns a/k in the lanes where k is positive and zero in
// the others.
func laneDivPositive(a, k laneW) laneW {
	zero := laneZero()
	return laneBlend(k.Greater(zero), a.Div(k), zero)
}

// blendAccW selects a where the mask is set and b otherwise.
func blendAccW(m maskW, a, b accW) accW { return laneBlend(m, a, b) }

// laneSlotsInPlace reports that laneSlots addresses the lanes of the vector
// itself, so a lane written through it needs no load afterwards.
const laneSlotsInPlace = true

// laneSlots returns the lanes of v as an array. A float lane vector is
// wideWidth lane scalars in memory, so the writes land in v directly.
func laneSlots(v *laneW, _ *[wideWidth]laneScalar) *[wideWidth]laneScalar {
	return (*[wideWidth]laneScalar)(unsafe.Pointer(v))
}

// A float lane vector must be exactly wideWidth lane scalars.
var _ [unsafe.Sizeof(laneW{})]struct{} = [wideWidth * unsafe.Sizeof(laneScalar(0))]struct{}{}
