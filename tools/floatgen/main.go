// Command floatgen writes the float twins of the hot files. It runs from the
// module root through go generate.
package main

import (
	"fmt"
	"os"

	"github.com/dhannyell/box2d-go/internal/floatgen"
)

func main() {
	out, err := floatgen.Generate(".")
	for name, src := range out {
		if err == nil {
			err = os.WriteFile(name, src, 0o644)
		}
	}
	if err != nil {
		fmt.Fprintln(os.Stderr, "floatgen:", err)
		os.Exit(1)
	}
}
