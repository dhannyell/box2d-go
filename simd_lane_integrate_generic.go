//go:build !box2d_simd || box2d_fixed || !goexperiment.simd || !go1.27 || !amd64

package b2

// integratePositions integrates the bodies one at a time.
func integratePositions(states []bodyState, h, maxLinearSpeed, maxAngularSpeed Q) {
	integratePositionsScalar(states, h, maxLinearSpeed, maxAngularSpeed)
}
