//go:build !box2d_fixed

package samples

import (
	"encoding/binary"
	"math"

	"github.com/dhannyell/box2d-go"
)

// appendScalarBytes appends the bits of a scalar in the byte order of the
// reference, which hashes the float32 values of a transform.
func appendScalarBytes(b []byte, q b2.Q) []byte {
	return binary.LittleEndian.AppendUint32(b, math.Float32bits(float32(b2.QToFloat64(q))))
}
