//go:build box2d_simd && !box2d_fixed && goexperiment.simd && go1.27 && amd64

package b2

import (
	"math"
	"math/rand"
	"slices"
	"testing"
	"unsafe"

	"github.com/dhannyell/box2d-go/internal/container"
)

// wideKernelFloat returns a small random value, or now and then a special one.
func wideKernelFloat(rng *rand.Rand) float32 {
	special := []float32{0, float32(math.Copysign(0, -1)), float32(math.Inf(1)), float32(math.Inf(-1)), float32(math.NaN()), 1e-38}
	if rng.Intn(32) == 0 {
		return special[rng.Intn(len(special))]
	}
	return rng.Float32()*4 - 2
}

// wideKernelCase builds random constraints over random body states. Every
// lane vector gets random values, some of them zeros of both signs,
// infinities and NaN; a lane group of rollingResistance or restitution is
// zero in about half the constraints so every path of the kernels runs.
func wideKernelCase(rng *rand.Rand, bodyCount, constraintCount int) ([]contactConstraintWide, []bodyState) {
	random := func() float32 { return wideKernelFloat(rng) }
	states := make([]bodyState, bodyCount)
	stateFloats := unsafe.Slice((*float32)(unsafe.Pointer(&states[0])), bodyCount*8)
	for i := range stateFloats {
		stateFloats[i] = random()
	}
	constraints := make([]contactConstraintWide, constraintCount)
	size := int(unsafe.Sizeof(contactConstraintWide{}))
	for i := range constraints {
		c := &constraints[i]
		floats := unsafe.Slice((*float32)(unsafe.Pointer(c)), size/4)
		for k := range floats {
			floats[k] = random()
		}
		for j := range wideWidth {
			c.indexA[j], c.indexB[j] = nullIndex, nullIndex
			if rng.Intn(8) != 0 {
				c.indexA[j] = rng.Intn(bodyCount)
			}
			if rng.Intn(8) != 0 {
				c.indexB[j] = rng.Intn(bodyCount)
			}
			c.storeA[j], c.storeB[j] = c.indexA[j], c.indexB[j]
			if rng.Intn(4) == 0 {
				c.storeA[j] = nullIndex
			}
			if rng.Intn(4) == 0 {
				c.storeB[j] = nullIndex
			}
		}
		c.hasRolling = rng.Intn(2) == 0
		for _, field := range []*laneW{&c.rollingResistance, &c.restitution} {
			lanes := laneSlots(field, nil)
			for g := 0; g < wideWidth; g += laneGroupWidth {
				if rng.Intn(2) == 0 {
					for j := g; j < g+laneGroupWidth; j++ {
						lanes[j] = 0
					}
				}
			}
		}
	}
	return constraints, states
}

func wideFloats[T any](s []T) []float32 {
	var zero T
	return unsafe.Slice((*float32)(unsafe.Pointer(&s[0])), len(s)*int(unsafe.Sizeof(zero))/4)
}

// sameFloats compares bit patterns, except that any two NaNs match: with two
// NaN operands x86 returns the first one, and the Go compiler may swap the
// operands of a commutative operation, so the NaN a lane ends with is not
// fixed by the source.
func sameFloats(a, b []float32) int {
	for i := range a {
		if math.Float32bits(a[i]) != math.Float32bits(b[i]) && !(a[i] != a[i] && b[i] != b[i]) {
			return i
		}
	}
	return -1
}

// TestWideKernelsAsmMatchGo runs each generated kernel and its Go
// counterpart on copies of the same random input and requires identical
// bits in the constraints and the body states, up to the NaN payload. Indices may repeat inside a
// constraint here, which the graph coloring rules out, but both versions
// scatter in the same lane order, so the result is still defined.
func TestWideKernelsAsmMatchGo(t *testing.T) {
	type kernel struct {
		name  string
		goFn  func(int, int, *stepContext, int)
		asmFn func(int, int, *stepContext, int)
	}
	kernels := []kernel{
		{"warmStart", warmStartContactsTaskWide, warmStartContactsTaskWideAsm},
		{"push", pushContactsTaskWide, pushContactsTaskWideAsm},
		{"relax", solveContactsTaskWide, solveContactsTaskWideAsm},
		{"restitution", applyRestitutionTaskWide, applyRestitutionTaskWideAsm},
	}
	rng := rand.New(rand.NewSource(7))
	for round := range 500 {
		constraints, states := wideKernelCase(rng, 24, 12)
		for _, k := range kernels {
			run := func(fn func(int, int, *stepContext, int)) ([]float32, []float32) {
				cs := append([]contactConstraintWide(nil), constraints...)
				ss := append([]bodyState(nil), states...)
				w := &world{
					contactSpeed:                 QFromInt(3),
					restitutionThreshold:         F(0.5),
					enableRestitutionPropagation: round%2 == 1,
				}
				graph := &constraintGraph{}
				graph.colors[0].contactConstraintsWide = cs
				context := &stepContext{world: w, states: ss, graph: graph, invH: QFromInt(60)}
				fn(0, len(cs), context, 0)
				return wideFloats(cs), wideFloats(ss)
			}
			goC, goS := run(k.goFn)
			asmC, asmS := run(k.asmFn)
			if i := sameFloats(goC, asmC); i >= 0 {
				size := int(unsafe.Sizeof(contactConstraintWide{})) / 4
				t.Fatalf("round %d %s: constraint %d differs at byte %d: go %v asm %v",
					round, k.name, i/size, 4*(i%size), goC[i], asmC[i])
			}
			if i := sameFloats(goS, asmS); i >= 0 {
				t.Fatalf("round %d %s: body %d differs at element %d: go %v asm %v",
					round, k.name, i/8, i%8, goS[i], asmS[i])
			}
		}
	}
}

// wideKernelContacts builds the padded contact list of the constraints, with
// nil lanes, missing bodies and one or two points.
func wideKernelContacts(rng *rand.Rand, bodyCount, constraintCount int) []*contactSim {
	contacts := make([]*contactSim, wideWidth*constraintCount)
	for i := range contacts {
		if rng.Intn(6) == 0 {
			continue
		}
		c := &contactSim{}
		for _, q := range []*Q{
			&c.invMassA, &c.invIA, &c.invMassB, &c.invIB,
			&c.friction, &c.restitution, &c.rollingResistance, &c.tangentSpeed,
			&c.manifold.Normal.X, &c.manifold.Normal.Y, &c.manifold.RollingImpulse,
		} {
			*q = laneScalarToQ(wideKernelFloat(rng))
		}
		for p := range c.manifold.Points {
			mp := &c.manifold.Points[p]
			for _, q := range []*Q{
				&mp.AnchorA.X, &mp.AnchorA.Y, &mp.AnchorB.X, &mp.AnchorB.Y, &mp.Separation,
				&mp.NormalImpulse, &mp.TangentImpulse, &mp.TotalNormalImpulse, &mp.NormalVelocity,
			} {
				*q = laneScalarToQ(wideKernelFloat(rng))
			}
		}
		if rng.Intn(2) == 0 {
			c.restitution = QZero()
		}
		if rng.Intn(2) == 0 {
			c.simFlags = simEnableHitEvent
		}
		c.contactId = i
		c.manifold.PointCount = 1 + rng.Intn(2)
		c.bodySimIndexA, c.bodySimIndexB = rng.Intn(bodyCount), rng.Intn(bodyCount)
		switch rng.Intn(6) {
		case 0:
			c.bodySimIndexA = nullIndex
		case 1:
			c.bodySimIndexB = nullIndex
		}
		contacts[i] = c
	}
	return contacts
}

// TestWidePrepareStoreAsmMatchGo runs the amd64 prepare and store stages and
// their Go counterparts on the same random contacts. The constraints start
// with garbage, so a lane that a stage forgets to write shows up.
func TestWidePrepareStoreAsmMatchGo(t *testing.T) {
	type result struct {
		constraints, contacts []float32
		anyRestitution, hits  bool
		hitBits               []uint64
	}
	rng := rand.New(rand.NewSource(11))
	for round := range 500 {
		const constraintCount = 6
		constraints, states := wideKernelCase(rng, 24, constraintCount)
		// Bytes after the flag are padding, which only the Go stage clears.
		flag := unsafe.Offsetof(contactConstraintWide{}.hasRolling)
		padded := unsafe.Offsetof(contactConstraintWide{}.invMassA) - flag
		for i := range constraints {
			clear(unsafe.Slice((*byte)(unsafe.Add(unsafe.Pointer(&constraints[i]), flag)), padded))
		}
		contacts := wideKernelContacts(rng, 24, constraintCount)

		run := func(stage func(context *stepContext)) result {
			cs := append([]contactConstraintWide(nil), constraints...)
			sims := make([]contactSim, len(contacts))
			pointers := make([]*contactSim, len(contacts))
			for i, c := range contacts {
				if c != nil {
					sims[i] = *c
					pointers[i] = &sims[i]
				}
			}
			w := &world{
				enableWarmStarting: round%4 != 0,
				hitEventThreshold:  F(0.5),
				taskContexts:       make([]taskContext, 1),
			}
			container.SetBitCountAndClear(&w.taskContexts[0].hitEventBitSet, len(contacts))
			context := &stepContext{
				world: w, states: states, contacts: pointers, contactConstraintsWide: cs,
				contactSoftness: softness{biasRate: F(3), massScale: F(0.75), impulseScale: F(0.25)},
				staticSoftness:  softness{biasRate: F(5), massScale: F(0.5), impulseScale: F(0.125)},
			}
			stage(context)
			tc := &w.taskContexts[0]
			return result{wideFloats(cs), wideFloats(sims), context.anyRestitution.Load(), tc.hasHitEvents, tc.hitEventBitSet.Bits}
		}
		check := func(name string, goR, asmR result) {
			t.Helper()
			if i := sameFloats(goR.constraints, asmR.constraints); i >= 0 {
				size := int(unsafe.Sizeof(contactConstraintWide{})) / 4
				t.Fatalf("round %d %s: constraint %d differs at byte %d: go %v asm %v",
					round, name, i/size, 4*(i%size), goR.constraints[i], asmR.constraints[i])
			}
			if i := sameFloats(goR.contacts, asmR.contacts); i >= 0 {
				size := int(unsafe.Sizeof(contactSim{})) / 4
				t.Fatalf("round %d %s: contact %d differs at byte %d: go %v asm %v",
					round, name, i/size, 4*(i%size), goR.contacts[i], asmR.contacts[i])
			}
			if goR.anyRestitution != asmR.anyRestitution || goR.hits != asmR.hits || !slices.Equal(goR.hitBits, asmR.hitBits) {
				t.Fatalf("round %d %s: the restitution or hit event flags differ", round, name)
			}
		}
		check("prepare",
			run(func(c *stepContext) { prepareContactsTaskWide(0, constraintCount, c) }),
			run(func(c *stepContext) { prepareContactsTaskWideAsm(0, constraintCount, c) }))
		check("store",
			run(func(c *stepContext) { storeImpulsesTaskWide(0, constraintCount, c, 0) }),
			run(func(c *stepContext) { storeImpulsesTaskWideInPlace(0, constraintCount, c, 0) }))
	}
}
