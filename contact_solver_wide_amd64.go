//go:build box2d_simd && !box2d_fixed && goexperiment.simd && go1.27 && amd64

package b2

import "unsafe"

// prepareContactWideAVX2 loads whole rows of a contact, so these fields must
// stay in order and without gaps.
var (
	_ [unsafe.Offsetof(contactSim{}.manifold)]struct{} = [unsafe.Offsetof(contactSim{}.invMassA) + 16]struct{}{}
	_ [unsafe.Offsetof(Manifold{}.Points)]struct{}     = [unsafe.Offsetof(Manifold{}.Normal) + 12]struct{}{}
	_ [unsafe.Offsetof(contactSim{}.simFlags)]struct{} = [unsafe.Offsetof(contactSim{}.friction) + 16]struct{}{}

	_ [unsafe.Offsetof(ManifoldPoint{}.TotalNormalImpulse)]struct{} = [28]struct{}{}
)

// prepareContactsTaskWideAsm is the amd64 prepare stage.
func prepareContactsTaskWideAsm(startIndex, endIndex int, context *stepContext) {
	states := context.states
	contactSoft, staticSoft := context.contactSoftness, context.staticSoftness
	contactPushRate := laneScalarFromQ(contactSoft.massScale.Mul(contactSoft.biasRate))
	staticPushRate := laneScalarFromQ(staticSoft.massScale.Mul(staticSoft.biasRate))
	warmStartScale := QZero()
	if context.world.enableWarmStarting {
		warmStartScale = QOne()
	}
	anyRestitution := false

	for i := startIndex; i < endIndex; i++ {
		constraint := &context.contactConstraintsWide[i]
		contacts := (*[wideWidth]*contactSim)(context.contacts[wideWidth*i:])
		pushRate := laneSlots(&constraint.pushRate, nil)
		massScale := laneSlots(&constraint.massScale, nil)
		impulseScale := laneSlots(&constraint.impulseScale, nil)
		var onePoint, twoPoints, sampled int32

		for j, contact := range contacts {
			if contact == nil {
				constraint.indexA[j], constraint.indexB[j] = nullIndex, nullIndex
				constraint.storeA[j], constraint.storeB[j] = nullIndex, nullIndex
				pushRate[j], massScale[j], impulseScale[j] = 0, 0, 0
				continue
			}

			manifold := &contact.manifold
			pointCount := manifold.PointCount
			if pointCount <= 0 || pointCount > 2 {
				panic("box2d: the manifold point count is out of range")
			}
			onePoint |= 1 << j
			if pointCount == 2 {
				twoPoints |= 1 << j
			}

			indexA, indexB := contact.bodySimIndexA, contact.bodySimIndexB
			// Only a dynamic body takes the velocity back, as
			// contactBody.store.
			storeA, storeB := nullIndex, nullIndex
			if indexA != nullIndex && states[indexA].flags&bodyDynamicFlag != 0 {
				storeA = indexA
			}
			if indexB != nullIndex && states[indexB].flags&bodyDynamicFlag != 0 {
				storeB = indexB
			}
			constraint.indexA[j], constraint.indexB[j] = indexA, indexB
			constraint.storeA[j], constraint.storeB[j] = storeA, storeB

			soft, push := &contactSoft, contactPushRate
			if indexA == nullIndex || indexB == nullIndex {
				soft, push = &staticSoft, staticPushRate
			}
			pushRate[j] = push
			massScale[j] = laneScalarFromQ(soft.massScale)
			impulseScale[j] = laneScalarFromQ(soft.impulseScale)

			haveRestitution := QZero().Less(contact.restitution)
			anyRestitution = anyRestitution || haveRestitution
			if haveRestitution || contact.simFlags&simEnableHitEvent != 0 {
				sampled |= 1 << j
			}
			for p := range pointCount {
				manifold.Points[p].NormalVelocity = QZero()
			}
		}

		prepareContactWideAVX2(constraint, &contacts[0], laneScalarFromQ(warmStartScale), onePoint, twoPoints)
		// Float lanes always run the rolling block, as prepareContactsTaskWide.
		constraint.hasRolling = signedZeroSurvives

		if sampled != 0 {
			for j, contact := range contacts {
				if sampled&(1<<j) != 0 {
					sampleNormalVelocityLane(constraint, contact, states, j)
				}
			}
		}
	}

	if anyRestitution {
		context.anyRestitution.Store(true)
	}
}

// sampleNormalVelocityLane stores the relative normal velocity of a contact,
// which restitution and the hit events read.
func sampleNormalVelocityLane(constraint *contactConstraintWide, contact *contactSim, states []bodyState, lane int) {
	vA, vB := Vec2Zero(), Vec2Zero()
	wA, wB := QZero(), QZero()
	if contact.bodySimIndexA != nullIndex {
		state := &states[contact.bodySimIndexA]
		vA, wA = state.linearVelocity, state.angularVelocity
	}
	if contact.bodySimIndexB != nullIndex {
		state := &states[contact.bodySimIndexB]
		vB, wB = state.linearVelocity, state.angularVelocity
	}
	manifold := &contact.manifold
	normal := manifold.Normal
	for p := range manifold.PointCount {
		mp := &manifold.Points[p]
		rA, rB := mp.AnchorA, mp.AnchorB
		dvx := vB.X.Sub(wB.Mul(rB.Y)).Sub(vA.X.Sub(wA.Mul(rA.Y)))
		dvy := vB.Y.Add(wB.Mul(rB.X)).Sub(vA.Y.Add(wA.Mul(rA.X)))
		vn := dvx.Mul(normal.X).Add(dvy.Mul(normal.Y))
		mp.NormalVelocity = vn
		laneSlots(&constraint.points[p].relativeVelocity, nil)[lane] = laneScalarFromQ(vn)
	}
}

// storeImpulsesTaskWideInPlace is the amd64 store stage. It reads the lanes
// where they are. Staging them with vector stores would leave the upper
// register halves set, and every scalar float operation then waits on them.
func storeImpulsesTaskWideInPlace(startIndex, endIndex int, context *stepContext, workerIndex int) {
	w := context.world
	taskContext := &w.taskContexts[workerIndex]
	negHitThreshold := w.hitEventThreshold.Neg()
	zero := QZero()
	for i := startIndex; i < endIndex; i++ {
		constraint := &context.contactConstraintsWide[i]
		contacts := (*[wideWidth]*contactSim)(context.contacts[wideWidth*i:])
		for j, contact := range contacts {
			if contact == nil {
				continue
			}

			manifold := &contact.manifold
			hit := false
			for p := range manifold.PointCount {
				cp := &constraint.points[p]
				mp := &manifold.Points[p]
				mp.NormalImpulse = laneScalarToQ(laneSlots(&cp.normalImpulse, nil)[j])
				mp.TangentImpulse = laneScalarToQ(laneSlots(&cp.tangentImpulse, nil)[j])
				mp.TotalNormalImpulse = laneScalarToQ(laneSlots(&cp.totalNormalImpulse, nil)[j])
				// The total impulse is 0 for a speculative point.
				hit = hit || mp.NormalVelocity.Less(negHitThreshold) && zero.Less(mp.TotalNormalImpulse)
			}
			manifold.RollingImpulse = laneScalarToQ(laneSlots(&constraint.rollingImpulse, nil)[j])

			if hit && contact.simFlags&simEnableHitEvent != 0 {
				taskContext.hitEventBitSet.SetBit(contact.contactId)
				taskContext.hasHitEvents = true
			}
		}
	}
}
