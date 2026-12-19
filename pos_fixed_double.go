//go:build box2d_double && box2d_fixed

package b2

// The large world mode and the fixed point mode exclude each other: Q32.32
// already spans +-2^31 m, so a double position adds nothing, and the double
// mode rounds floats outward, which a fixed grid has no use for.
func init() {
	box2d_double_and_box2d_fixed_are_mutually_exclusive()
}
