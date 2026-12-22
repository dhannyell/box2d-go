//go:build box2d_fixed

package b2

import (
	"math"

	"github.com/dhannyell/box2d-go/internal/container"
	"github.com/dhannyell/fixed"
)

// The library has one scalar per build mode. This file is the fixed-point
// mode: Q32.32 from github.com/dhannyell/fixed. Apart from the fixed SIMD
// lanes, it is the only file of the library that imports that module; every
// other file builds its numbers through the constructors below.

type (
	// Q is a signed Q32.32 fixed-point number.
	Q = fixed.Q32

	// Vec2 is a 2D vector. It represents a point or a free vector.
	Vec2 = fixed.Vec2

	// Rot is a 2D rotation, stored as a sine and cosine pair.
	Rot = fixed.Rot
)

// ScalarMode names the scalar mode of this build: "float" or "fixed".
const ScalarMode = "fixed"

// QZero returns zero.
func QZero() Q { return fixed.Q32Zero() }

// QOne returns one.
func QOne() Q { return fixed.Q32One() }

// QHalf returns one half.
func QHalf() Q { return fixed.Q32Half() }

// QFromInt returns the integer i as a scalar.
func QFromInt(i int) Q { return fixed.Q32FromInt(i) }

// QFromRatio returns num/den, rounded the way the scalar rounds a division.
func QFromRatio(num, den int) Q { return fixed.Q32FromRatio(num, den) }

// QMustParse returns the decimal literal s as a scalar. It panics when s is
// not a decimal number.
func QMustParse(s string) Q { return fixed.Q32MustParse(s) }

// QMaxValue returns the largest scalar. A computation that leaves the
// representable range saturates to it; see IsValidQ.
func QMaxValue() Q { return fixed.Q32MaxValue() }

// qSubSum returns a - (b + c). The float mode rounds once in double; fixed
// point is exact apart from saturation.
func qSubSum(a, b, c Q) Q { return a.Sub(b.Add(c)) }

// qAddSum returns a + (b + c).
func qAddSum(a, b, c Q) Q { return a.Add(b.Add(c)) }

// QMinValue returns the smallest scalar.
func QMinValue() Q { return fixed.Q32MinValue() }

// qInfinity stands for INFINITY where the tree seeds its empty nodes.
// Fixed point has no infinity; the largest value is only ever compared,
// so the empty node never saturates an operation.
func qInfinity() Q { return fixed.Q32MaxValue() }

// RotIdentity returns the rotation by zero turns.
func RotIdentity() Rot { return fixed.RotIdentity() }

// MakeRot returns the rotation by the angle t, in turns.
func MakeRot(t Q) Rot { return fixed.RotFromTurns(t) }

// atan2Turns returns the angle of (x, y), in turns.
func atan2Turns(y, x Q) Q { return fixed.Atan2Turns(y, x) }

// A joint keeps its angles, its limits, its angular offset and its angular
// motor speed in the angle unit of the mode (D-004). Fixed mode keeps turns:
// one turn is one unit, so the unwind is exact, and angleRadians converts an
// angle where it enters an error.
func angleFromTurns(t Q) Q { return t }

func angleToTurns(a Q) Q { return a }

func angleRadians(a Q) Q { return a.Mul(tau) }

// relativeAngle returns the angle of b relative to a, in the angle unit.
func relativeAngle(a, b Rot) Q { return RelativeAngle(a, b) }

// unwindAngle reduces an angle in the angle unit to half a turn.
func unwindAngle(a Q) Q { return UnwindAngle(a) }

var (
	// The fixed mode uses zero as its rounding-noise threshold.
	scalarEpsilon = QZero()

	// The fixed mode squares its rounding-noise threshold.
	scalarEpsilonSq = scalarEpsilon.Mul(scalarEpsilon)

	// upstream 100.0f * FLT_EPSILON, about 1.2e-5. One raw unit is 2^-32.
	normalizedTolerance = QFromRatio(1, 1<<16)
)

// recip scales by the reciprocal of a denominator. Fixed mode keeps the
// denominator and divides at each use, because a Q32.32 reciprocal keeps
// only the leading bits of a large value (D-006).
type recip struct{ d Q }

func makeRecip(d Q) recip { return recip{d: d} }

func (r recip) scale(x Q) Q { return x.Div(r.d) }

func (r recip) scaleVec(v Vec2) Vec2 { return v.Div(r.d) }

// belowEpsilon reports whether a non-negative x is below the rounding noise
// of the fixed-point format.
func belowEpsilon(x Q) bool { return x.Eq(QZero()) }

// belowEpsilonSq reports whether a squared length is below fixed-point
// rounding noise.
func belowEpsilonSq(x Q) bool { return x.Eq(QZero()) }

// belowNormalizeFloor reports whether a squared length is zero. The float
// floor of 1000 * FLT_MIN is far below one raw unit (D-012).
func belowNormalizeFloor(x Q) bool { return x.Eq(QZero()) }

// sensorOverlaps reports whether a sensor overlap distance is below the
// fixed-point format's rounding noise.
func sensorOverlaps(distance Q) bool { return distance.Eq(QZero()) }

// IsValidQ reports whether a is a usable value. Fixed-point arithmetic has
// no NaN and no infinity; it saturates instead, so a saturated value is the
// signal that a computation left the representable range.
func IsValidQ(a Q) bool {
	return !a.Eq(QMinValue()) && !a.Eq(QMaxValue())
}

// qBits returns the bits the checksum folds.
func qBits(q Q) uint64 { return uint64(q.Raw()) }

// QFromFloat64 returns f rounded to the nearest Q32.32 value, with exact
// halves away from zero as QMustParse rounds them. It saturates outside the
// Q32.32 range and panics on NaN. The scaling and the rounding are exact, so
// a constant converts to the same scalar on every architecture. A float64
// computed at run time is only as portable as its computation: Go fuses a
// multiply and an add into one rounding on arm64, and on amd64 with
// GOAMD64=v3.
func QFromFloat64(f float64) Q {
	if f != f {
		panic("box2d: QFromFloat64 of NaN")
	}
	raw := math.Round(f * (1 << 32))
	if raw >= 1<<63 {
		return QMaxValue()
	}
	if raw < -(1 << 63) {
		return QMinValue()
	}
	return fixed.Q32FromRaw(int64(raw))
}

// QToFloat64 returns q as a float64, rounded to nearest where q has more
// than 53 significant bits.
func QToFloat64(q Q) float64 { return float64(q.Raw()) / (1 << 32) }

// The contact stages solve on a narrower grid than the rest of the solver:
// Q16.16 values, with Q48.16 accumulators for the velocities and the total
// impulse. Both have 16 fraction bits, so a widen or a narrow is exact
// inside the Q16 range.
type (
	// qc is the contact scalar. Its products round to nearest.
	qc struct{ v fixed.Q16 }

	// qa is the contact accumulator.
	qa struct{ v fixed.Q48 }

	// vec2c is a contact vector.
	vec2c struct{ X, Y qc }

	// rotc is a contact rotation.
	rotc struct{ Sin, Cos qc }
)

// qcFrom rounds x to the contact grid.
func qcFrom(x Q) qc { return qc{x.ToQ16Round()} }

// qaFrom rounds x to the accumulator grid.
func qaFrom(x Q) qa { return qa{x.ToQ48Round()} }

func (a qc) toQ() Q             { return a.v.ToQ32() }
func (a qc) widen() qa          { return qa{a.v.ToQ48()} }
func (a qc) Add(b qc) qc        { return qc{a.v.Add(b.v)} }
func (a qc) Sub(b qc) qc        { return qc{a.v.Sub(b.v)} }
func (a qc) Mul(b qc) qc        { return qc{a.v.MulRound(b.v)} }
func (a qc) Neg() qc            { return qc{a.v.Neg()} }
func (a qc) Max(b qc) qc        { return qc{a.v.Max(b.v)} }
func (a qc) Min(b qc) qc        { return qc{a.v.Min(b.v)} }
func (a qc) Div(b qc) qc        { return qc{a.v.Div(b.v)} }
func (a qc) Clamp(lo, hi qc) qc { return qc{a.v.Clamp(lo.v, hi.v)} }
func (a qc) Less(b qc) bool     { return a.v.Less(b.v) }
func (a qc) Eq(b qc) bool       { return a.v.Eq(b.v) }

func (a qa) toQ() Q       { return a.v.ToQ32() }
func (a qa) narrow() qc   { return qc{a.v.ToQ16()} }
func (a qa) Add(b qa) qa  { return qa{a.v.Add(b.v)} }
func (a qa) Sub(b qa) qa  { return qa{a.v.Sub(b.v)} }
func (a qa) Eq(b qa) bool { return a.v.Eq(b.v) }

// rollingBound returns rr·total, rounded once, and narrows only the product.
// The total of two points can pass the Q16 range, so it splits into an
// integer part, whose product is exact, and a fraction in [0, 1).
func rollingBound(rr qc, total qa) qc {
	hi := total.v.Floor()
	lo := total.v.Sub(hi).ToQ16()
	return qc{hi.Mul16(rr.v).MulAdd16Round(rr.v, lo).ToQ16()}
}

// The Q32 contact path (contact_solver_q32.go) is the same solver on the
// scalar grid. Its types wrap Q, so every conversion is the identity and the
// products truncate like the rest of the solver.
type (
	// qcw is the contact scalar of the Q32 path.
	qcw struct{ v Q }

	// qaw is the contact accumulator of the Q32 path.
	qaw struct{ v Q }

	// vec2cw is a contact vector of the Q32 path.
	vec2cw struct{ X, Y qcw }

	// rotcw is a contact rotation of the Q32 path.
	rotcw struct{ Sin, Cos qcw }
)

func qcwFrom(x Q) qcw { return qcw{x} }

func qawFrom(x Q) qaw { return qaw{x} }

func (a qcw) toQ() Q               { return a.v }
func (a qcw) widen() qaw           { return qaw(a) }
func (a qcw) Add(b qcw) qcw        { return qcw{a.v.Add(b.v)} }
func (a qcw) Sub(b qcw) qcw        { return qcw{a.v.Sub(b.v)} }
func (a qcw) Mul(b qcw) qcw        { return qcw{a.v.Mul(b.v)} }
func (a qcw) Neg() qcw             { return qcw{a.v.Neg()} }
func (a qcw) Max(b qcw) qcw        { return qcw{a.v.Max(b.v)} }
func (a qcw) Min(b qcw) qcw        { return qcw{a.v.Min(b.v)} }
func (a qcw) Div(b qcw) qcw        { return qcw{a.v.Div(b.v)} }
func (a qcw) Clamp(lo, hi qcw) qcw { return qcw{a.v.Clamp(lo.v, hi.v)} }
func (a qcw) Less(b qcw) bool      { return a.v.Less(b.v) }
func (a qcw) Eq(b qcw) bool        { return a.v.Eq(b.v) }

func (a qaw) toQ() Q        { return a.v }
func (a qaw) narrow() qcw   { return qcw(a) }
func (a qaw) Add(b qaw) qaw { return qaw{a.v.Add(b.v)} }
func (a qaw) Sub(b qaw) qaw { return qaw{a.v.Sub(b.v)} }
func (a qaw) Eq(b qaw) bool { return a.v.Eq(b.v) }

func (v vec2cw) Add(o vec2cw) vec2cw { return vec2cw{X: v.X.Add(o.X), Y: v.Y.Add(o.Y)} }
func (v vec2cw) Sub(o vec2cw) vec2cw { return vec2cw{X: v.X.Sub(o.X), Y: v.Y.Sub(o.Y)} }
func (v vec2cw) Mul(s qcw) vec2cw    { return vec2cw{X: v.X.Mul(s), Y: v.Y.Mul(s)} }
func (v vec2cw) Dot(o vec2cw) qcw    { return v.X.Mul(o.X).Add(v.Y.Mul(o.Y)) }

// Apply rotates the vector v by r.
func (r rotcw) Apply(v vec2cw) vec2cw {
	return vec2cw{
		X: r.Cos.Mul(v.X).Sub(r.Sin.Mul(v.Y)),
		Y: r.Sin.Mul(v.X).Add(r.Cos.Mul(v.Y)),
	}
}

// rollingBound32 returns rr·total on the scalar grid.
func rollingBound32(rr qcw, total qaw) qcw { return qcw{rr.v.Mul(total.v)} }

func (v vec2c) Add(o vec2c) vec2c { return vec2c{X: v.X.Add(o.X), Y: v.Y.Add(o.Y)} }
func (v vec2c) Sub(o vec2c) vec2c { return vec2c{X: v.X.Sub(o.X), Y: v.Y.Sub(o.Y)} }
func (v vec2c) Mul(s qc) vec2c    { return vec2c{X: v.X.Mul(s), Y: v.Y.Mul(s)} }
func (v vec2c) Dot(o vec2c) qc    { return v.X.Mul(o.X).Add(v.Y.Mul(o.Y)) }

// Apply rotates the vector v by r.
func (r rotc) Apply(v vec2c) vec2c {
	return vec2c{
		X: r.Cos.Mul(v.X).Sub(r.Sin.Mul(v.Y)),
		Y: r.Sin.Mul(v.X).Add(r.Cos.Mul(v.Y)),
	}
}

// The lane window is the range of inverse masses the Q16.16 contact grid
// resolves: a coefficient below 2^-6 keeps fewer than ten bits, and one at
// 2^15 or above does not fit. A contact with a coefficient outside the
// window solves on the scalar grid, in contact_solver_q32.go.
var (
	laneWindowLow  = QFromRatio(1, 1<<6)
	laneWindowHigh = QFromInt(1 << 15)
)

// contactFitsLane reports whether every nonzero inverse mass and inertia of
// the contact is inside the lane window.
func contactFitsLane(cs *contactSim) bool {
	return fitsLaneWindow(cs.invMassA) && fitsLaneWindow(cs.invMassB) && fitsLaneWindow(cs.invIA) && fitsLaneWindow(cs.invIB)
}

func fitsLaneWindow(inv Q) bool {
	return inv.Eq(QZero()) || (!inv.Less(laneWindowLow) && inv.Less(laneWindowHigh))
}

// allocateContactConstraints32 reserves the Q32 scratch of every color, after
// the family scratch; the step frees it first.
func allocateContactConstraints32(w *world, context *stepContext, colors *[graphColorCount]graphColor) {
	count := 0
	for i := range graphColorCount {
		count += len(colors[i].contacts32)
	}
	constraints, mem := container.ArenaSlice[contactConstraint32](&w.arena, count, "contact constraint q32")
	context.contactConstraintMem32 = mem
	base := 0
	for i := range graphColorCount {
		color := &colors[i]
		n := len(color.contacts32)
		color.contactConstraints32 = constraints[base : base+n : base+n]
		base += n
	}
}

// prepareContacts32 builds the Q32 constraints of every color. A color
// solves its Q32 contacts with the formulas of its family.
func prepareContacts32(context *stepContext) {
	for i := range graphColorCount {
		color := &context.graph.colors[i]
		prepareContactRange32(0, len(color.contacts32), context, color.contacts32, color.contactConstraints32, i != overflowIndex)
	}
}

// warmStartContacts32 applies the stored impulses of a range of the Q32
// contacts of one color.
func warmStartContacts32(startIndex, endIndex int, context *stepContext, colorIndex int) {
	warmStartContactRange32(startIndex, endIndex, context, context.graph.colors[colorIndex].contactConstraints32, colorIndex != overflowIndex)
}

// pushContacts32 solves the non-penetration of a range of the Q32 contacts
// of one color.
func pushContacts32(startIndex, endIndex int, context *stepContext, colorIndex int) {
	pushContactRange32(startIndex, endIndex, context, context.graph.colors[colorIndex].contactConstraints32, colorIndex != overflowIndex)
}

// solveContacts32 relaxes a range of the Q32 contacts of one color.
func solveContacts32(startIndex, endIndex int, context *stepContext, colorIndex int) {
	constraints := context.graph.colors[colorIndex].contactConstraints32
	if colorIndex == overflowIndex {
		solveContactRangeSerial32(startIndex, endIndex, context, constraints)
		return
	}
	solveContactRange32(startIndex, endIndex, context, constraints)
}

// applyRestitution32 applies restitution to a range of the Q32 contacts of
// one color.
func applyRestitution32(startIndex, endIndex int, context *stepContext, colorIndex int) {
	applyRestitutionRange32(startIndex, endIndex, context, context.graph.colors[colorIndex].contactConstraints32, colorIndex != overflowIndex)
}

// storeImpulses32 stores the impulses of the Q32 contacts of every color.
// It runs on the main worker.
func storeImpulses32(context *stepContext) {
	for i := range graphColorCount {
		color := &context.graph.colors[i]
		storeImpulseRange32(0, len(color.contacts32), context, color.contacts32, color.contactConstraints32, 0)
	}
}

// getLengthAndNormalize returns the length and the fixed-point Normalize.
// The fixed format has no floor below one raw unit (D-012).
func getLengthAndNormalize(v Vec2) (Q, Vec2) {
	return v.Len(), v.Normalize()
}
