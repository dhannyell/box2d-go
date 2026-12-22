//go:build box2d_simd && !box2d_fixed && goexperiment.simd && go1.27 && amd64

package b2

import (
	"simd/archsimd"
	"unsafe"
)

// loadBox loads a box as lower x, lower y, upper x, upper y.
func loadBox(a *AABB) archsimd.Float32x4 {
	return archsimd.LoadFloat32x4Array((*[4]float32)(unsafe.Pointer(a)))
}

// unionPair stores in box the union of the boxes of a children pair. It
// corresponds to b2UnionPairV in src/simd.h.
func unionPair(box *AABB, pair *[2]treeNode) {
	if !wideEnabled {
		unionPairScalar(box, pair)
		return
	}
	a, b := loadBox(&pair[0].aabb), loadBox(&pair[1].aabb)
	union := a.Min(b).ConcatPermuteScalars(0, 1, 6, 7, a.Max(b))
	union.StoreArray((*[4]float32)(unsafe.Pointer(box)))
}

// overlapPairMask returns the lanes whose boxes overlap and whether it tested
// them. Bits 0 to 3 are (a0,b0) (a0,b1) (a1,b0) (a1,b1). It corresponds to
// b2OverlapPairMask in src/simd.h.
func overlapPairMask(pairA, pairB *[2]treeNode) (mask int, tested bool) {
	if !wideEnabled {
		return 0xF, false
	}
	a0, a1 := loadBox(&pairA[0].aabb), loadBox(&pairA[1].aabb)
	b0, b1 := loadBox(&pairB[0].aabb), loadBox(&pairB[1].aabb)

	aLowerX := a0.ConcatPermuteScalars(0, 0, 4, 4, a1)
	aLowerY := a0.ConcatPermuteScalars(1, 1, 5, 5, a1)
	aUpperX := a0.ConcatPermuteScalars(2, 2, 6, 6, a1)
	aUpperY := a0.ConcatPermuteScalars(3, 3, 7, 7, a1)

	bLower := b0.ConcatPermuteScalars(0, 1, 4, 5, b1)
	bUpper := b0.ConcatPermuteScalars(2, 3, 6, 7, b1)
	bLowerX := bLower.ConcatPermuteScalars(0, 2, 4, 6, bLower)
	bLowerY := bLower.ConcatPermuteScalars(1, 3, 5, 7, bLower)
	bUpperX := bUpper.ConcatPermuteScalars(0, 2, 4, 6, bUpper)
	bUpperY := bUpper.ConcatPermuteScalars(1, 3, 5, 7, bUpper)

	x := aLowerX.LessEqual(bUpperX).And(bLowerX.LessEqual(aUpperX))
	y := aLowerY.LessEqual(bUpperY).And(bLowerY.LessEqual(aUpperY))
	return int(x.And(y).ToBits()), true
}
