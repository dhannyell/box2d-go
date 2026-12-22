//go:build box2d_simd && !box2d_fixed && goexperiment.simd && go1.27 && amd64 && purego

package b2

import (
	"simd/archsimd"
	"unsafe"
)

// solveContactsTaskWideAsm falls back to the Go relax stage.
func solveContactsTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	solveContactsTaskWide(startIndex, endIndex, context, colorIndex)
}

// warmStartContactsTaskWideAsm falls back to the Go warm start stage.
func warmStartContactsTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	warmStartContactsTaskWide(startIndex, endIndex, context, colorIndex)
}

// pushContactsTaskWideAsm falls back to the Go push stage.
func pushContactsTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	pushContactsTaskWide(startIndex, endIndex, context, colorIndex)
}

// applyRestitutionTaskWideAsm falls back to the Go restitution stage.
func applyRestitutionTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	applyRestitutionTaskWide(startIndex, endIndex, context, colorIndex)
}

// zeroContact stands for an empty lane.
var zeroContact contactSim

// transposeRowsW turns eight rows into eight field vectors.
//
//go:alwaysinline
func transposeRowsW(r0, r1, r2, r3, r4, r5, r6, r7 archsimd.Float32x8) (a, b, c, d, e, f, g, h laneW) {
	t0 := r0.ConcatPermuteScalarsGrouped(0, 1, 4, 5, r1)
	t1 := r0.ConcatPermuteScalarsGrouped(2, 3, 6, 7, r1)
	t2 := r2.ConcatPermuteScalarsGrouped(0, 1, 4, 5, r3)
	t3 := r2.ConcatPermuteScalarsGrouped(2, 3, 6, 7, r3)
	t4 := r4.ConcatPermuteScalarsGrouped(0, 1, 4, 5, r5)
	t5 := r4.ConcatPermuteScalarsGrouped(2, 3, 6, 7, r5)
	t6 := r6.ConcatPermuteScalarsGrouped(0, 1, 4, 5, r7)
	t7 := r6.ConcatPermuteScalarsGrouped(2, 3, 6, 7, r7)
	c0 := t0.ConcatPermuteScalarsGrouped(0, 2, 4, 6, t2)
	c1 := t0.ConcatPermuteScalarsGrouped(1, 3, 5, 7, t2)
	c2 := t1.ConcatPermuteScalarsGrouped(0, 2, 4, 6, t3)
	c3 := t1.ConcatPermuteScalarsGrouped(1, 3, 5, 7, t3)
	d0 := t4.ConcatPermuteScalarsGrouped(0, 2, 4, 6, t6)
	d1 := t4.ConcatPermuteScalarsGrouped(1, 3, 5, 7, t6)
	d2 := t5.ConcatPermuteScalarsGrouped(0, 2, 4, 6, t7)
	d3 := t5.ConcatPermuteScalarsGrouped(1, 3, 5, 7, t7)
	return laneW{v: c0.ConcatPermute128Scalars(0, 2, d0)}, laneW{v: c1.ConcatPermute128Scalars(0, 2, d1)},
		laneW{v: c2.ConcatPermute128Scalars(0, 2, d2)}, laneW{v: c3.ConcatPermute128Scalars(0, 2, d3)},
		laneW{v: c0.ConcatPermute128Scalars(1, 3, d0)}, laneW{v: c1.ConcatPermute128Scalars(1, 3, d1)},
		laneW{v: c2.ConcatPermute128Scalars(1, 3, d2)}, laneW{v: c3.ConcatPermute128Scalars(1, 3, d3)}
}

// rowAtW loads eight consecutive fields of a contact.
//
//go:alwaysinline
func rowAtW(p *contactSim, off uintptr) archsimd.Float32x8 {
	return archsimd.LoadFloat32x8Array((*[wideWidth]laneScalar)(unsafe.Add(unsafe.Pointer(p), off)))
}

// gatherRowsW loads the fields at off from eight contacts.
//
//go:alwaysinline
func gatherRowsW(l *[wideWidth]*contactSim, off uintptr) (a, b, c, d, e, f, g, h laneW) {
	return transposeRowsW(rowAtW(l[0], off), rowAtW(l[1], off), rowAtW(l[2], off), rowAtW(l[3], off),
		rowAtW(l[4], off), rowAtW(l[5], off), rowAtW(l[6], off), rowAtW(l[7], off))
}

// prepareContactWideAVX2 is the Go form of the assembly kernel. The operation
// order is that of prepareContactsTaskWide, so the bits match.
func prepareContactWideAVX2(c *contactConstraintWide, contacts **contactSim, warmStartScale float32, onePoint, twoPoints int32) {
	src := (*[wideWidth]*contactSim)(unsafe.Pointer(contacts))
	var l [wideWidth]*contactSim
	var have [2][wideWidth]laneScalar
	for j := range wideWidth {
		l[j] = src[j]
		if l[j] == nil {
			l[j] = &zeroContact
		}
		have[0][j] = laneScalar(onePoint >> j & 1)
		have[1][j] = laneScalar(twoPoints >> j & 1)
	}
	var s contactSim
	zero, one, scale := laneZero(), laneSplat(QOne()), laneW{v: archsimd.BroadcastFloat32x8(warmStartScale)}
	mA, iA, mB, iB, nx, ny, roll, _ := gatherRowsW(&l, unsafe.Offsetof(s.invMassA))
	c.invMassA, c.invIA, c.invMassB, c.invIB = mA, iA, mB, iB
	n := vec2W{x: nx, y: ny}
	c.normal = n
	c.rollingImpulse = scale.Mul(roll)
	c.friction, c.restitution, c.rollingResistance, c.tangentSpeed, _, _, _, _ = gatherRowsW(&l, unsafe.Offsetof(s.friction))
	k := iA.Add(iB)
	c.rollingMass = laneBlend(k.Greater(zero), laneW{v: one.v.Div(k.v)}, zero)
	t := vec2W{x: ny, y: nx.Neg()}
	m := mA.Add(mB)
	off := unsafe.Offsetof(s.manifold) + unsafe.Offsetof(s.manifold.Points)
	for p := range 2 {
		cp := &c.points[p]
		ax, ay, bx, by, sep, ni, ti, _ := gatherRowsW(&l, off+uintptr(p)*unsafe.Sizeof(s.manifold.Points[0]))
		is := laneLoad(&have[p]).Greater(zero)
		ax, ay = laneBlend(is, ax, zero), laneBlend(is, ay, zero)
		bx, by = laneBlend(is, bx, zero), laneBlend(is, by, zero)
		cp.anchorA, cp.anchorB = vec2W{x: ax, y: ay}, vec2W{x: bx, y: by}
		cp.baseSeparation = laneBlend(is, sep.Sub(bx.Sub(ax).Mul(nx).Add(by.Sub(ay).Mul(ny))), zero)
		cp.normalImpulse = laneBlend(is, scale.Mul(ni), zero)
		cp.tangentImpulse = laneBlend(is, scale.Mul(ti), zero)
		cp.relativeVelocity, cp.restitutionImpulse = zero, zero
		cp.totalNormalImpulse = zero.toAcc()
		rnA, rnB := crossW(cp.anchorA, n), crossW(cp.anchorB, n)
		kn := m.Add(iA.Mul(rnA.Mul(rnA))).Add(iB.Mul(rnB.Mul(rnB)))
		cp.normalMass = laneBlend(is, laneBlend(kn.Greater(zero), laneW{v: one.v.Div(kn.v)}, zero), zero)
		rtA, rtB := crossW(cp.anchorA, t), crossW(cp.anchorB, t)
		kt := m.Add(iA.Mul(rtA.Mul(rtA))).Add(iB.Mul(rtB.Mul(rtB)))
		cp.tangentMass = laneBlend(is, laneBlend(kt.Greater(zero), laneW{v: one.v.Div(kt.v)}, zero), zero)
	}
}
