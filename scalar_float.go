//go:build !box2d_fixed

package b2

import (
	"math"
	"strconv"
)

// The library has one scalar per build mode. This file is the float mode:
// float32. Every product and division sits inside an explicit float32
// conversion. The conversion is a no-op on the value, but the Go spec makes
// it a rounding point, so the compiler cannot fuse the product with a
// following add. No float64 detour: it costs three conversions per product
// for the same bits.

type (
	// Q is a float32 scalar. Only the constructors make one.
	Q struct{ v float32 }

	// Vec2 is a 2D vector. It represents a point or a free vector.
	Vec2 struct {
		X, Y Q
	}

	// Rot is a 2D rotation, stored as a sine and cosine pair.
	Rot struct {
		Sin, Cos Q
	}
)

var (
	// floatPi is the reference B2_PI rounded to float32.
	floatPi = QMustParse("3.14159265359")

	// floatTau is one full turn in radians.
	floatTau = floatPi.Add(floatPi)

	// floatThreePi bounds the inline case of unwindAngle. Three times a
	// float32 is exact in float32 only by luck, so the product is float64
	// and the comparison happens there.
	floatThreePi = float32(3 * float64(floatPi.v))

	// The float mode uses FLT_EPSILON as its rounding-noise threshold.
	scalarEpsilon = QMustParse("1.1920929e-7")

	// The float mode squares FLT_EPSILON for squared-length comparisons.
	scalarEpsilonSq = scalarEpsilon.Mul(scalarEpsilon)

	// normalizeFloor is 1000 * FLT_MIN, the squared length at or below which
	// the reference treats a vector as zero. The constant rounds once to
	// float32, as the C product does.
	normalizeFloor = Q{v: float32(1000 * 0x1p-126)}

	// The float mode uses 10 * FLT_EPSILON for sensor overlap tests.
	sensorOverlapDistance = QFromInt(10).Mul(scalarEpsilon)

	// The reference uses 100 * FLT_EPSILON for normalized vectors.
	normalizedTolerance = QFromInt(100).Mul(scalarEpsilon)
)

// ScalarMode names the scalar mode of this build: "float" or "fixed".
const ScalarMode = "float"

// QZero returns zero.
func QZero() Q { return Q{0} }

// QOne returns one.
func QOne() Q { return Q{1} }

// QHalf returns one half.
func QHalf() Q { return Q{0.5} }

// QFromInt returns the integer i as a scalar.
func QFromInt(i int) Q { return Q{float32(i)} }

// QFromRatio returns num/den, rounded to float32.
func QFromRatio(num, den int) Q {
	return Q{float32(float64(num) / float64(den))}
}

// QMustParse returns the decimal literal s as a scalar. It panics when s is
// not a decimal number.
func QMustParse(s string) Q { return Q{mustParseFloat32(s)} }

// mustParseFloat32 stays out of line so that QMustParse fits the inlining
// budget, like the constructors of the fixed mode.
//
//go:noinline
func mustParseFloat32(s string) float32 {
	f, err := strconv.ParseFloat(s, 32)
	if err != nil {
		panic(err)
	}
	return float32(f)
}

// QMaxValue returns the largest finite float32 scalar.
func QMaxValue() Q { return Q{math.MaxFloat32} }

// QMinValue returns the smallest finite float32 scalar.
func QMinValue() Q { return Q{-math.MaxFloat32} }

// qInfinity returns positive infinity. The tree seeds its empty nodes with
// it, as b2MakeEmptyNode does with INFINITY.
func qInfinity() Q { return Q{float32(math.Inf(1))} }

// RotIdentity returns the rotation by zero turns.
func RotIdentity() Rot { return Rot{Sin: QZero(), Cos: QOne()} }

// MakeRot returns the rotation by the angle t, in turns.
func MakeRot(t Q) Rot {
	x := Q{t.v - t.Round().v}
	return makeRotRadians(Q{float32(x.v * floatTau.v)})
}

// makeRotRadians is b2ComputeCosSin after its unwind: the rotation by the
// angle radians, in [-pi, pi].
func makeRotRadians(radians Q) Rot {
	pi2 := Q{float32(floatPi.v * floatPi.v)}
	var c Q
	if radians.v < float32(-0.5*floatPi.v) {
		y := Q{radians.v + floatPi.v}
		y2 := Q{float32(y.v * y.v)}
		c = Q{float32(-(pi2.v - float32(4*y2.v)) / (pi2.v + y2.v))}
	} else if radians.v > float32(0.5*floatPi.v) {
		y := Q{radians.v - floatPi.v}
		y2 := Q{float32(y.v * y.v)}
		c = Q{float32(-(pi2.v - float32(4*y2.v)) / (pi2.v + y2.v))}
	} else {
		y2 := Q{float32(radians.v * radians.v)}
		c = Q{float32((pi2.v - float32(4*y2.v)) / (pi2.v + y2.v))}
	}

	var s Q
	if radians.v < 0 {
		y := Q{radians.v + floatPi.v}
		p := Q{floatPi.v - y.v}
		numerator := Q{float32(float32(-16*y.v) * p.v)}
		denominator := Q{float32(5*pi2.v) - float32(float32(4*y.v)*p.v)}
		s = Q{float32(numerator.v / denominator.v)}
	} else {
		p := Q{floatPi.v - radians.v}
		numerator := Q{float32(float32(16*radians.v) * p.v)}
		denominator := Q{float32(5*pi2.v) - float32(float32(4*radians.v)*p.v)}
		s = Q{float32(numerator.v / denominator.v)}
	}

	mag := Q{float32(s.v*s.v) + float32(c.v*c.v)}.Sqrt()
	invMag := QZero()
	if mag.v > 0 {
		invMag = Q{float32(1 / mag.v)}
	}
	return Rot{Sin: Q{float32(s.v * invMag.v)}, Cos: Q{float32(c.v * invMag.v)}}
}

// atan2Turns returns the angle of (x, y), in turns.
func atan2Turns(y, x Q) Q { return Q{float32(atan2Radians(y, x).v / floatTau.v)} }

// atan2Radians is b2Atan2: the angle of (x, y), in radians.
func atan2Radians(y, x Q) Q {
	if x.v == 0 && y.v == 0 {
		return QZero()
	}

	ax := x.Abs()
	ay := y.Abs()
	mx := ay.Max(ax)
	mn := ay.Min(ax)
	a := Q{float32(mn.v / mx.v)}

	s := Q{float32(a.v * a.v)}
	c := Q{float32(s.v * a.v)}
	q := Q{float32(s.v * s.v)}
	r := Q{float32(0.024840285*q.v) + 0.18681418}
	t := Q{float32(-0.094097948*q.v) - 0.33213072}
	r = Q{float32(r.v*s.v) + t.v}
	r = Q{float32(r.v*c.v) + a.v}

	if ay.v > ax.v {
		r = Q{1.57079637 - r.v}
	}
	if x.v < 0 {
		r = Q{3.14159274 - r.v}
	}
	if y.v < 0 {
		r = Q{-r.v}
	}
	return r
}

// A joint keeps its angles, its limits, its angular offset and its angular
// motor speed in the angle unit of the mode (D-004). Float mode keeps
// radians, the unit of the reference, so each joint computes its errors as
// the reference does. The API converts from turns and back.
func angleFromTurns(t Q) Q { return Q{float32(t.v * floatTau.v)} }

func angleToTurns(a Q) Q { return Q{float32(a.v / floatTau.v)} }

func angleRadians(a Q) Q { return a }

// relativeAngle is b2RelativeAngle(a, b): the angle of b relative to a,
// b - a, in radians.
func relativeAngle(a, b Rot) Q {
	s := Q{float32(a.Cos.v*b.Sin.v) - float32(a.Sin.v*b.Cos.v)}
	c := Q{float32(a.Cos.v*b.Cos.v) + float32(a.Sin.v*b.Sin.v)}
	return atan2Radians(s, c)
}

// unwindAngle is b2UnwindAngle of v3.2. The angle is clamped to one million
// and reduced in float64: adding and removing 1.5 * 2^52 rounds the number
// of turns to the nearest integer, ties to even. The conversions keep the
// product apart from the subtraction, so no target fuses them.
func unwindAngle(a Q) Q {
	x := a.v
	if x < -1e6 {
		x = -1e6
	} else if x > 1e6 {
		x = 1e6
	}
	const roundToNearest = 6755399441055744.0
	twoPi := float64(floatTau.v)
	d := float64(x)
	k := float64(d/twoPi+roundToNearest) - roundToNearest
	return Q{float32(d - float64(k*twoPi))}
}

// Add returns q+o.
func (q Q) Add(o Q) Q { return Q{q.v + o.v} }

// Sub returns q-o.
func (q Q) Sub(o Q) Q { return Q{q.v - o.v} }

// Mul returns q*o. The conversion blocks fusion with a following add.
func (q Q) Mul(o Q) Q { return Q{float32(q.v * o.v)} }

// Div returns q/o. The conversion blocks fusion with a following add.
func (q Q) Div(o Q) Q { return Q{float32(q.v / o.v)} }

// Sqrt returns the square root, rounded once to float32.
// qSubSum returns a - (b + c) with one rounding to float32, as upstream
// computes the fat bounds in double.
func qSubSum(a, b, c Q) Q {
	return Q{float32(float64(a.v) - (float64(b.v) + float64(c.v)))}
}

// qAddSum returns a + (b + c) with one rounding to float32, as upstream
// computes the fat bounds in double.
func qAddSum(a, b, c Q) Q {
	return Q{float32(float64(a.v) + (float64(b.v) + float64(c.v)))}
}

func (q Q) Sqrt() Q { return Q{float32(math.Sqrt(float64(q.v)))} }

// Neg returns -q.
func (q Q) Neg() Q { return Q{-q.v} }

// Abs returns q with its sign bit cleared.
func (q Q) Abs() Q {
	return Q{math.Float32frombits(math.Float32bits(q.v) &^ (1 << 31))}
}

// Eq reports whether q equals o.
func (q Q) Eq(o Q) bool { return q.v == o.v }

// Less reports whether q is less than o.
func (q Q) Less(o Q) bool { return q.v < o.v }

// Greater reports whether q is greater than o.
func (q Q) Greater(o Q) bool { return q.v > o.v }

// Cmp returns -1 when q < o, 0 when q == o, and 1 when q > o.
func (q Q) Cmp(o Q) int {
	if q.v < o.v {
		return -1
	}
	if q.v > o.v {
		return 1
	}
	return 0
}

// Min returns the smaller of q and o.
func (q Q) Min(o Q) Q {
	if q.v < o.v {
		return q
	}
	return o
}

// Max returns the larger of q and o.
func (q Q) Max(o Q) Q {
	if q.v > o.v {
		return q
	}
	return o
}

// Clamp returns q limited to [lo, hi].
func (q Q) Clamp(lo, hi Q) Q {
	if q.v < lo.v {
		return lo
	}
	if q.v > hi.v {
		return hi
	}
	return q
}

// Round returns the nearest integer, with halves away from zero.
func (q Q) Round() Q { return Q{float32(math.Round(float64(q.v)))} }

// Int returns q truncated toward zero.
func (q Q) Int() int { return int(q.v) }

// String returns q in the shortest float32 decimal form.
func (q Q) String() string {
	return strconv.FormatFloat(float64(q.v), 'g', -1, 32)
}

// Add returns the component-wise sum of two vectors.
func (v Vec2) Add(o Vec2) Vec2 {
	return Vec2{X: Q{v.X.v + o.X.v}, Y: Q{v.Y.v + o.Y.v}}
}

// Sub returns the component-wise difference of two vectors.
func (v Vec2) Sub(o Vec2) Vec2 {
	return Vec2{X: Q{v.X.v - o.X.v}, Y: Q{v.Y.v - o.Y.v}}
}

// Mul returns v scaled by s.
func (v Vec2) Mul(s Q) Vec2 {
	return Vec2{X: Q{float32(v.X.v * s.v)}, Y: Q{float32(v.Y.v * s.v)}}
}

// Div returns v divided by s.
func (v Vec2) Div(s Q) Vec2 {
	return Vec2{X: Q{float32(v.X.v / s.v)}, Y: Q{float32(v.Y.v / s.v)}}
}

// Dot returns the dot product of two vectors.
func (v Vec2) Dot(o Vec2) Q {
	return Q{float32(v.X.v*o.X.v) + float32(v.Y.v*o.Y.v)}
}

// LenSq returns the squared length of the vector.
func (v Vec2) LenSq() Q { return v.Dot(v) }

// Len returns the length of the vector.
func (v Vec2) Len() Q { return v.LenSq().Sqrt() }

// Normalize returns a unit vector with the same direction as v. A vector
// whose squared length is at or below 1000 * FLT_MIN returns the zero
// vector, as b2Normalize does.
func (v Vec2) Normalize() Vec2 {
	lengthSquared := v.LenSq()
	if normalizeFloor.v < lengthSquared.v {
		s := Q{float32(1 / lengthSquared.Sqrt().v)}
		return Vec2{X: Q{float32(s.v * v.X.v)}, Y: Q{float32(s.v * v.Y.v)}}
	}
	return Vec2{}
}

// getLengthAndNormalize follows b2GetLengthAndNormalize: at or below the
// floor of Normalize the length is zero too.
func getLengthAndNormalize(v Vec2) (Q, Vec2) {
	lengthSquared := v.LenSq()
	if normalizeFloor.v < lengthSquared.v {
		length := lengthSquared.Sqrt()
		s := Q{float32(1 / length.v)}
		return length, Vec2{X: Q{float32(s.v * v.X.v)}, Y: Q{float32(s.v * v.Y.v)}}
	}
	return QZero(), Vec2{}
}

// Distance returns the distance between v and o.
func (v Vec2) Distance(o Vec2) Q { return v.Sub(o).Len() }

// DistanceSq returns the squared distance between v and o.
func (v Vec2) DistanceSq(o Vec2) Q { return v.Sub(o).LenSq() }

// Lerp linearly interpolates between v and target by t.
func (v Vec2) Lerp(target Vec2, t Q) Vec2 {
	return v.Add(target.Sub(v).Mul(t))
}

// Apply rotates the vector v by r.
func (r Rot) Apply(v Vec2) Vec2 {
	return Vec2{
		X: Q{float32(r.Cos.v*v.X.v) - float32(r.Sin.v*v.Y.v)},
		Y: Q{float32(r.Sin.v*v.X.v) + float32(r.Cos.v*v.Y.v)},
	}
}

// Mul composes the rotations: the result rotates by r then by o.
func (r Rot) Mul(o Rot) Rot {
	return Rot{
		Sin: Q{float32(r.Sin.v*o.Cos.v) + float32(r.Cos.v*o.Sin.v)},
		Cos: Q{float32(r.Cos.v*o.Cos.v) - float32(r.Sin.v*o.Sin.v)},
	}
}

// Normalize rescales r to unit length. A zero r returns a zero rotation. The
// body works on raw floats to stay inside the inline budget.
func (r Rot) Normalize() Rot {
	s, c := r.Sin.v, r.Cos.v
	inv := float32(math.Sqrt(float64(float32(s*s) + float32(c*c))))
	if inv > 0 {
		inv = 1 / inv
	}
	return Rot{Sin: Q{float32(s * inv)}, Cos: Q{float32(c * inv)}}
}

// recip scales by the reciprocal of a denominator. Float mode rounds the
// reciprocal once and multiplies by it, as the reference does (D-006).
type recip struct{ inv Q }

func makeRecip(d Q) recip { return recip{inv: Q{float32(1 / d.v)}} }

func (r recip) scale(x Q) Q { return Q{float32(x.v * r.inv.v)} }

func (r recip) scaleVec(v Vec2) Vec2 { return v.Mul(r.inv) }

// belowEpsilon reports whether a non-negative x is below the rounding noise
// of the float32 format.
func belowEpsilon(x Q) bool { return x.v < scalarEpsilon.v }

// belowEpsilonSq reports whether a squared length is below float32 rounding
// noise.
func belowEpsilonSq(x Q) bool { return x.v < scalarEpsilonSq.v }

// belowNormalizeFloor reports whether a squared length is below
// 1000 * FLT_MIN, the floor of b2Normalize.
func belowNormalizeFloor(x Q) bool { return x.v < normalizeFloor.v }

// sensorOverlaps reports whether a sensor overlap distance is below the
// float32 sensor threshold.
func sensorOverlaps(distance Q) bool { return distance.v < sensorOverlapDistance.v }

// IsValidQ reports whether a is finite in the float32 format.
func IsValidQ(a Q) bool {
	return math.Float32bits(a.v)&0x7f800000 != 0x7f800000
}

// qBits returns the bits the checksum folds.
func qBits(q Q) uint64 { return uint64(math.Float32bits(q.v)) }

// QFromFloat64 returns f rounded to the nearest float32. The rounding is the
// same on every architecture, so a constant converts to the same scalar
// everywhere. A float64 computed at run time is only as portable as its
// computation: Go fuses a multiply and an add into one rounding on arm64,
// and on amd64 with GOAMD64=v3.
// A decimal literal rounds to float64 first, so a long literal can differ
// from QMustParse in the last bit.
func QFromFloat64(f float64) Q { return Q{float32(f)} }

// QToFloat64 returns q as a float64. The conversion is exact.
func QToFloat64(q Q) float64 { return float64(q.v) }

// The float mode solves contacts in its one scalar, so the contact types
// are aliases and the conversions do nothing.
type (
	qc    = Q
	qa    = Q
	vec2c = Vec2
	rotc  = Rot
)

func qcFrom(x Q) qc { return x }

func qaFrom(x Q) qa { return x }

func (q Q) toQ() Q { return q }

// widen has no caller in the float build; floatgen needs it to type-check
// the shared source.
func (q Q) widen() Q { return q } //nolint:unused

func (q Q) narrow() Q { return q }

// rollingBound returns the rolling resistance bound rr·total.
func rollingBound(rr qc, total qa) qc { return Q{float32(rr.v * total.v)} }

// Float mode has one grid, so every contact fits the lane and the Q32 path
// is empty. These stubs keep the dispatch one source for both modes.

// contactConstraint32 keeps the color layout available in float mode.
type contactConstraint32 struct{}

// contactFitsLane reports that every contact fits the float lane.
func contactFitsLane(*contactSim) bool { return true }

func allocateContactConstraints32(*world, *stepContext, *[graphColorCount]graphColor) {}

func prepareContacts32(*stepContext) {}

func warmStartContacts32(int, int, *stepContext, int) {}

func pushContacts32(int, int, *stepContext, int) {}

func solveContacts32(int, int, *stepContext, int) {}

func applyRestitution32(int, int, *stepContext, int) {}

func storeImpulses32(*stepContext) {}
