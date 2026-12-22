//go:build box2d_double && !box2d_fixed

package b2

// posFloats reads a position as two float64 values; no narrowing happens.
func posFloats(p Pos) []float64 { return []float64{p.X, p.Y} }

// The double witness. Under the box2d_double tag the checksum folds the bits
// of each world position as two float64 values (checksumPos) instead of two
// float32 values, so the same simulation hashes to a different integer than
// the float witness. The simulation of the witness scene is the same one the
// float build runs. The value is pinned on the build host for this tag.
const checksumWitness uint64 = 437848164999225205
