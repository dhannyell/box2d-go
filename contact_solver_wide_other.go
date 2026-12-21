//go:build box2d_simd && (box2d_fixed || !goexperiment.simd || !go1.27 || !amd64)

package b2

// solveContactsTaskWideAsm falls back to the Go relax stage.
func solveContactsTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	solveContactsTaskWide(startIndex, endIndex, context, colorIndex)
}

// warmStartContactsTaskWideAsm falls back to the Go warm start stage.
func warmStartContactsTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	warmStartContactsTaskWide(startIndex, endIndex, context, colorIndex)
}

// pushContactsTaskWideAsm falls back to the Go push stage.
func pushContactsTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	pushContactsTaskWide(startIndex, endIndex, context, colorIndex)
}

// applyRestitutionTaskWideAsm falls back to the Go restitution stage.
func applyRestitutionTaskWideAsm(startIndex, endIndex int, context *stepContext, colorIndex int) {
	applyRestitutionTaskWide(startIndex, endIndex, context, colorIndex)
}

// prepareContactsTaskWideAsm falls back to the Go prepare stage.
func prepareContactsTaskWideAsm(startIndex, endIndex int, context *stepContext) {
	prepareContactsTaskWide(startIndex, endIndex, context)
}

// storeImpulsesTaskWideInPlace falls back to the store stage with staging.
func storeImpulsesTaskWideInPlace(startIndex, endIndex int, context *stepContext, workerIndex int) {
	storeImpulsesTaskWide(startIndex, endIndex, context, workerIndex)
}
