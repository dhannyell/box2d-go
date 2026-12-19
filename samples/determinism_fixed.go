//go:build box2d_fixed

package samples

import (
	"encoding/binary"

	"github.com/dhannyell/box2d-go"
)

// appendScalarBytes appends the raw bits of a scalar, as the reference hash
// reads the bytes of a float.
func appendScalarBytes(b []byte, q b2.Q) []byte {
	return binary.LittleEndian.AppendUint64(b, uint64(q.Raw()))
}
