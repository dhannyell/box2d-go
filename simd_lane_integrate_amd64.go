//go:build box2d_simd && !box2d_fixed && goexperiment.simd && go1.27 && amd64

package b2

import (
	"simd/archsimd"
	"unsafe"
)

// integratePositions integrates eight bodies at a time and leaves the groups
// with a locked or a capped body, and the tail, to the scalar body.
func integratePositions(states []bodyState, h, maxLinearSpeed, maxAngularSpeed Q) {
	for wideEnabled && len(states) >= wideWidth {
		states = states[integratePositionsW(states, h, maxLinearSpeed, maxAngularSpeed):]
		n := min(len(states), wideWidth)
		integratePositionsScalar(states[:n], h, maxLinearSpeed, maxAngularSpeed)
		states = states[n:]
	}
	integratePositionsScalar(states, h, maxLinearSpeed, maxAngularSpeed)
}

// integratePositionsW integrates full groups up to the first one that needs a
// lock or a speed limit, and returns the number of bodies done.
func integratePositionsW(states []bodyState, h, maxLinearSpeed, maxAngularSpeed Q) int {
	hh := archsimd.BroadcastFloat32x8(h.v)
	one := archsimd.BroadcastFloat32x8(1)
	zero := archsimd.BroadcastFloat32x8(0)
	maxLinear2 := archsimd.BroadcastFloat32x8(maxLinearSpeed.v * maxLinearSpeed.v)
	maxAngular2 := archsimd.BroadcastFloat32x8(maxAngularSpeed.v * maxAngularSpeed.v)
	locks := archsimd.BroadcastInt32x8(int32(bodyAllLocks))
	done := 0
	for done+wideWidth <= len(states) {
		b := (*[wideWidth][wideWidth]float32)(unsafe.Pointer((*[wideWidth]bodyState)(states[done:])))
		r0 := archsimd.LoadFloat32x8Array(&b[0])
		r1 := archsimd.LoadFloat32x8Array(&b[1])
		r2 := archsimd.LoadFloat32x8Array(&b[2])
		r3 := archsimd.LoadFloat32x8Array(&b[3])
		r4 := archsimd.LoadFloat32x8Array(&b[4])
		r5 := archsimd.LoadFloat32x8Array(&b[5])
		r6 := archsimd.LoadFloat32x8Array(&b[6])
		r7 := archsimd.LoadFloat32x8Array(&b[7])

		// Lower halves hold v, w, flags; upper halves hold dp, dq.
		a0 := r0.ConcatPermute128Scalars(0, 2, r4)
		a1 := r1.ConcatPermute128Scalars(0, 2, r5)
		a2 := r2.ConcatPermute128Scalars(0, 2, r6)
		a3 := r3.ConcatPermute128Scalars(0, 2, r7)
		e0 := r0.ConcatPermute128Scalars(1, 3, r4)
		e1 := r1.ConcatPermute128Scalars(1, 3, r5)
		e2 := r2.ConcatPermute128Scalars(1, 3, r6)
		e3 := r3.ConcatPermute128Scalars(1, 3, r7)

		t0 := a0.ConcatPermuteScalarsGrouped(0, 1, 4, 5, a1)
		t1 := a0.ConcatPermuteScalarsGrouped(2, 3, 6, 7, a1)
		t2 := a2.ConcatPermuteScalarsGrouped(0, 1, 4, 5, a3)
		t3 := a2.ConcatPermuteScalarsGrouped(2, 3, 6, 7, a3)
		vx := t0.ConcatPermuteScalarsGrouped(0, 2, 4, 6, t2)
		vy := t0.ConcatPermuteScalarsGrouped(1, 3, 5, 7, t2)
		w := t1.ConcatPermuteScalarsGrouped(0, 2, 4, 6, t3)
		fl := t1.ConcatPermuteScalarsGrouped(1, 3, 5, 7, t3)

		fast := vx.Mul(vx).Add(vy.Mul(vy)).Greater(maxLinear2).Or(w.Mul(w).Greater(maxAngular2))
		if fast.ToBits() != 0 || !fl.AsInt32x8().And(locks).IsZero() {
			break
		}

		u0 := e0.ConcatPermuteScalarsGrouped(0, 1, 4, 5, e1)
		u1 := e0.ConcatPermuteScalarsGrouped(2, 3, 6, 7, e1)
		u2 := e2.ConcatPermuteScalarsGrouped(0, 1, 4, 5, e3)
		u3 := e2.ConcatPermuteScalarsGrouped(2, 3, 6, 7, e3)
		px := u0.ConcatPermuteScalarsGrouped(0, 2, 4, 6, u2)
		py := u0.ConcatPermuteScalarsGrouped(1, 3, 5, 7, u2)
		s := u1.ConcatPermuteScalarsGrouped(0, 2, 4, 6, u3)
		c := u1.ConcatPermuteScalarsGrouped(1, 3, 5, 7, u3)

		px = px.Add(hh.Mul(vx))
		py = py.Add(hh.Mul(vy))
		d := hh.Mul(w)
		c2 := c.Sub(d.Mul(s))
		s2 := s.Add(d.Mul(c))
		mag := s2.Mul(s2).Add(c2.Mul(c2)).Sqrt()
		inv := one.Div(mag).Masked(mag.Greater(zero))
		s2 = s2.Mul(inv)
		c2 = c2.Mul(inv)

		u0 = px.ConcatPermuteScalarsGrouped(0, 1, 4, 5, py)
		u1 = px.ConcatPermuteScalarsGrouped(2, 3, 6, 7, py)
		u2 = s2.ConcatPermuteScalarsGrouped(0, 1, 4, 5, c2)
		u3 = s2.ConcatPermuteScalarsGrouped(2, 3, 6, 7, c2)
		o0 := u0.ConcatPermuteScalarsGrouped(0, 2, 4, 6, u2)
		o1 := u0.ConcatPermuteScalarsGrouped(1, 3, 5, 7, u2)
		o2 := u1.ConcatPermuteScalarsGrouped(0, 2, 4, 6, u3)
		o3 := u1.ConcatPermuteScalarsGrouped(1, 3, 5, 7, u3)
		o0.GetLo().StoreArray((*[4]float32)(b[0][4:]))
		o1.GetLo().StoreArray((*[4]float32)(b[1][4:]))
		o2.GetLo().StoreArray((*[4]float32)(b[2][4:]))
		o3.GetLo().StoreArray((*[4]float32)(b[3][4:]))
		o0.GetHi().StoreArray((*[4]float32)(b[4][4:]))
		o1.GetHi().StoreArray((*[4]float32)(b[5][4:]))
		o2.GetHi().StoreArray((*[4]float32)(b[6][4:]))
		o3.GetHi().StoreArray((*[4]float32)(b[7][4:]))

		done += wideWidth
	}

	// Without this the scalar SSE code that follows stalls.
	archsimd.ClearAVXUpperBits()
	return done
}
