//go:build !box2d_simd || box2d_fixed || !goexperiment.simd || !go1.27 || !amd64

package b2

// unionPair stores in box the union of the boxes of a children pair.
func unionPair(box *AABB, pair *[2]treeNode) { unionPairScalar(box, pair) }

// overlapPairMask tests no lane, so the caller tests the ones it needs.
func overlapPairMask(_, _ *[2]treeNode) (mask int, tested bool) { return 0xF, false }
