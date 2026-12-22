//go:build !tinygo

package b2

// TinyGo cannot compile the go/ast and go/format packages of the generators.
import (
	"bytes"
	"os"
	"testing"

	"github.com/dhannyell/box2d-go/internal/floatgen"
	"github.com/dhannyell/box2d-go/internal/q32gen"
)

// TestQ32ContactSolverIsFresh keeps contact_solver_q32.go in step with
// contact_solver.go; run go generate after a change to the source.
func TestQ32ContactSolverIsFresh(t *testing.T) {
	src, err := os.ReadFile("contact_solver.go")
	if err != nil {
		t.Fatal(err)
	}
	want, err := q32gen.Generate(src)
	if err != nil {
		t.Fatal(err)
	}
	got, err := os.ReadFile("contact_solver_q32.go")
	if err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(got, want) {
		t.Fatal("contact_solver_q32.go is stale; run go generate")
	}
}

// TestFloatTwinsAreFresh keeps the float twins in step with their sources.
func TestFloatTwinsAreFresh(t *testing.T) {
	twins, err := floatgen.Generate(".")
	if err != nil {
		t.Fatal(err)
	}
	for name, want := range twins {
		got, err := os.ReadFile(name)
		if err != nil {
			t.Fatal(err)
		}
		if !bytes.Equal(got, want) {
			t.Errorf("%s is stale; run go generate", name)
		}
	}
}
