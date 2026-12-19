//go:build box2d_validate

package b2

// validateSolverSetsDebug runs the solver-set validation from the mutation
// paths that the reference validates. Build with -tags box2d_validate to
// turn it on; see validate_release.go for why it is off by default.
func validateSolverSetsDebug(w *world) { validateSolverSets(w) }

// validateTreeDebug runs the tree validation behind DynamicTree.Validate.
func validateTreeDebug(tree *dynamicTree) { tree.validate() }

// validateTreeNoMovedDebug runs the check after a tree rebuild.
func validateTreeNoMovedDebug(tree *dynamicTree) { tree.validateNoMoved() }
