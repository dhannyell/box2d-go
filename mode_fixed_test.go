//go:build box2d_fixed

package b2

import (
	"math"
	"testing"

	"github.com/dhannyell/fixed"
)

// The trace stores radians; each mode reaches them on its own path, so the 0-ulp budget of atan2.txt holds.
func conformanceAtan2Radians(y, x Q) Q { return atan2Turns(y, x).Mul(tau) }

// conformanceRotFromRadians builds the rotation by a radian angle through
// the turn of MakeRot.
func conformanceRotFromRadians(radians float32) Rot {
	return MakeRot(QFromFloat64(float64(radians) / (2 * QToFloat64(Pi()))))
}

// radiansF64 returns a joint angle in radians. Fixed mode keeps turns.
func radiansF64(a Q) float64 { return qToF64(a) * 2 * math.Pi }

// qUlps returns n raw Q32.32 units, where one ulp is 2^-32.
func qUlps(n int64) Q { return fixed.Q32FromRaw(n) }

// contactRounding is the largest error of one rounding to the contact grid.
func contactRounding() Q { return fixed.Q32FromRaw(1 << 15) }

// mirrorTolerance preserves the fixed-mode absolute mirror tolerance.
func mirrorTolerance(fixedTolerance, _ float64) float64 { return fixedTolerance }

func resetSaturationCount() { fixed.ResetSaturationCount() }

func saturationCount() uint64 { return fixed.SaturationCount() }

// f64Atan2 is the exact atan2: the fixed atan2 is exact to 2^-20 turn.
func f64Atan2(y, x float64) float64 { return math.Atan2(y, x) }

// Rebased when the body state took radians (D-004) and the colored contacts
// took the normal impulse of b2SolveContactsTask (D-018), and when the shape
// stopped folding the retired enlargedAABB flag (v3.2 phase 2), and when the
// body flags became one word, the shape folded its AABB margin and its
// custom filtering flag, and the body its safety factor (v3.2 phase 3), and
// when the solver, contacts and islands switched to v3.2 (v3.2 phase 5), and when the world stopped folding the
// retired speculative switch (v3.2 phase 6).
const checksumWitness uint64 = 6842509056957177071

// TestChecksumContactsIgnoreCreationOrder checks the contact graph as well as
// the body and shape folds. The second world reverses both object creation and
// contact orientation, but represents the same physical state. Only the
// fixed mode promises the same bits from both sides: the float mode rounds
// the mirrored manifold differently.
func TestChecksumContactsIgnoreCreationOrder(t *testing.T) {
	positions := [3]Vec2{v2(0, 0), {X: QMustParse("0.75")}, v2(4, 0)}
	build := func(order [3]int, reverseContact bool) WorldId {
		worldId := createTestWorld(t)
		var bodies [3]BodyId
		for _, index := range order {
			bodies[index] = addDynamicCircle(t, worldId, positions[index])
		}

		w := getWorldFromId(worldId)
		shapeA := firstShape(w, bodies[0])
		shapeB := firstShape(w, bodies[1])
		if reverseContact {
			shapeA, shapeB = shapeB, shapeA
		}
		createContact(w, shapeA, shapeB)
		c := &w.contacts[0]
		cs := getContactSim(w, c)
		xfA := getBodyTransformQuick(w, &w.bodies[shapeA.bodyId])
		xfB := getBodyTransformQuick(w, &w.bodies[shapeB.bodyId])
		updateContact(w, cs, shapeA, xfA, Vec2Zero(), shapeB, xfB, Vec2Zero())
		return worldId
	}

	world1 := build([3]int{0, 1, 2}, false)
	world2 := build([3]int{2, 1, 0}, true)
	if got, want := Checksum(world2), Checksum(world1); got != want {
		t.Fatalf("contact checksum after reversed creation = %d, want %d", got, want)
	}
}

func TestDrawNumberRoundsLabelsWithoutFloat(t *testing.T) {
	for _, tc := range []struct {
		value  string
		places int
		want   string
	}{
		{"1.125", 2, "1.12"}, {"1.375", 2, "1.38"}, {"-1.375", 2, "-1.38"}, {"0", 2, "0.00"}, {"-0.001", 2, "-0.00"}, {"9.999", 2, "10.00"}, {"2147483647.5", 2, "2147483647.50"},
	} {
		if got := drawNumber(QMustParse(tc.value), tc.places); got != tc.want {
			t.Errorf("%s: %s, want %s", tc.value, got, tc.want)
		}
	}
}

// TestQFromFloat64Rounds checks that a float64 converts as QMustParse rounds a
// decimal: to the nearest raw value, with halves away from zero, saturating
// outside the range.
func TestQFromFloat64Rounds(t *testing.T) {
	const ulp = 1.0 / (1 << 32)
	cases := []struct {
		name string
		f    float64
		want Q
	}{
		{"decimal", 0.35, QMustParse("0.35")},
		{"negative decimal", -1000.125, QMustParse("-1000.125")},
		{"half up", 1.5 * ulp, fixed.Q32FromRaw(2)},
		{"half down", -1.5 * ulp, fixed.Q32FromRaw(-2)},
		{"below half", 0.4 * ulp, QZero()},
		{"largest", math.Inf(1), QMaxValue()},
		{"smallest", math.Inf(-1), QMinValue()},
		{"too large", 1 << 40, QMaxValue()},
		{"too small", -(1 << 40), QMinValue()},
	}
	for _, tc := range cases {
		if got := QFromFloat64(tc.f); got.Raw() != tc.want.Raw() {
			t.Errorf("%s: QFromFloat64(%v) raw = %d, want %d", tc.name, tc.f, got.Raw(), tc.want.Raw())
		}
	}
	if got := QToFloat64(QFromFloat64(0.375)); got != 0.375 {
		t.Errorf("round trip = %v, want 0.375", got)
	}
	requirePanic(t, func() { QFromFloat64(math.NaN()) })
}

// TestStepRejectsASaturatedTimeStep keeps the fixed-only saturation case.
func TestStepRejectsASaturatedTimeStep(t *testing.T) {
	worldId := createTestWorld(t)
	requirePanic(t, func() { worldId.Step(QMaxValue(), 4) })
}

// TestStepPartitionsContactsByTheLaneWindow sends the contact of a 200000 kg
// box to the Q32 path and keeps the contact of a unit box in the lane.
func TestStepPartitionsContactsByTheLaneWindow(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	boxOnGround(t, worldId, QZero())
	heavyBox(worldId, Vec2{X: QFromInt(2), Y: QHalf()}, Vec2{})

	worldId.Step(stepDt(), 4)

	if w.contactCount32 != 1 {
		t.Fatalf("the step solved %d contacts in Q32, want 1", w.contactCount32)
	}
	for i := range w.contacts {
		c := &w.contacts[i]
		if c.setIndex != awakeSet {
			continue
		}
		cs := getContactSim(w, c)
		heavy := !fitsLaneWindow(cs.invMassA) || !fitsLaneWindow(cs.invMassB)
		if heavy != !contactFitsLane(cs) {
			t.Errorf("contact %d fits the lane %t with inverse masses %v and %v", i, contactFitsLane(cs), cs.invMassA, cs.invMassB)
		}
	}
}
