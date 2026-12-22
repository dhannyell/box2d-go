package b2

import (
	"math"
	"runtime"
	"testing"

	"github.com/dhannyell/box2d-go/internal/container"
)

// This file measures the scalar penalty of Q32.32 against float64, and the
// allocation contract of Step. The velocity pair is the micro number; the
// Step pair mirrors the whole pipeline. A micro number diagnoses; only a
// composite benchmark decides an optimization.

const benchBodyCount = 1024

// makeBenchContext builds the integration inputs directly, without a world,
// so the benchmark isolates the arithmetic.
func makeBenchContext() *stepContext {
	w := &world{gravity: Vec2{Y: QFromInt(-10)}}

	dt := QOne().Div(QFromInt(60))
	context := &stepContext{
		world:             w,
		dt:                dt,
		invDt:             QFromInt(60),
		h:                 dt.Div(QFromInt(4)),
		subStepCount:      4,
		maxLinearVelocity: QFromInt(400),
	}

	damping := QMustParse("0.1")
	context.sims = make([]bodySim, benchBodyCount)
	context.states = make([]bodyState, benchBodyCount)
	for i := range benchBodyCount {
		sim := &context.sims[i]
		sim.invMass = QOne()
		sim.invInertia = QFromInt(6)
		sim.linearDamping = damping
		sim.angularDamping = damping
		sim.gravityScale = QOne()
		state := &context.states[i]
		state.linearVelocity = Vec2{X: QFromInt(i % 7), Y: QFromInt(i % 5)}
		state.angularVelocity = QMustParse("0.25")
	}
	return context
}

func BenchmarkIntegrateQ(b *testing.B) {
	context := makeBenchContext()
	b.ResetTimer()
	for range b.N {
		integrateVelocitiesTask(0, benchBodyCount, context)
	}
}

// f64BodySim mirrors the bodySim fields that the pipeline reads. The sleep
// fields of the body flatten into the sim, so the float64 pipeline stays one
// flat pass like the Q pipeline over the awake set.
type f64BodySim struct {
	invMass        float64
	invInertia     float64
	linearDamping  float64
	angularDamping float64
	gravityScale   float64
	forceX, forceY float64
	torque         float64

	px, py   float64
	qc, qs   float64
	cx, cy   float64
	c0x, c0y float64
	r0c, r0s float64
	lcx, lcy float64

	maxExtent      float64
	sleepTime      float64
	sleepThreshold float64

	isSpeedCapped     bool
	allowFastRotation bool
}

// f64BodyState mirrors the bodyState fields that the pipeline writes.
type f64BodyState struct {
	vx, vy   float64
	w        float64
	dpx, dpy float64
	dqc, dqs float64
}

// f64Shape mirrors one polygon shape: its local vertices and both bounds as
// [lower x, lower y, upper x, upper y].
type f64Shape struct {
	verts [4][2]float64
	aabb  [4]float64
	fat   [4]float64
}

// integrateVelocitiesF64 mirrors integrateVelocitiesTask line by line over
// float64, with the division-based damping of fixed mode and the angular
// velocity in radians per second.
func integrateVelocitiesF64(sims []f64BodySim, states []f64BodyState, gravityX, gravityY, h, invDt, maxLinearSpeed float64) {
	const tauF64 = 2 * math.Pi
	maxAngularSpeed := 0.125 * tauF64 * invDt
	maxLinearSpeedSquared := maxLinearSpeed * maxLinearSpeed
	maxAngularSpeedSquared := maxAngularSpeed * maxAngularSpeed

	for i := range sims {
		sim := &sims[i]
		state := &states[i]

		vx, vy := state.vx, state.vy
		w := state.w

		linearDamping := 1 + h*sim.linearDamping
		angularDamping := 1 + h*sim.angularDamping

		gravityScale := 0.0
		if sim.invMass > 0 {
			gravityScale = sim.gravityScale
		}

		deltaX := sim.forceX*(h*sim.invMass) + gravityX*(h*gravityScale)
		deltaY := sim.forceY*(h*sim.invMass) + gravityY*(h*gravityScale)
		deltaW := h * sim.invInertia * sim.torque

		vx = deltaX + vx/linearDamping
		vy = deltaY + vy/linearDamping
		w = deltaW + w/angularDamping

		if vx*vx+vy*vy > maxLinearSpeedSquared {
			ratio := maxLinearSpeed / math.Sqrt(vx*vx+vy*vy)
			vx *= ratio
			vy *= ratio
			sim.isSpeedCapped = true
		}

		if w*w > maxAngularSpeedSquared && !sim.allowFastRotation {
			ratio := maxAngularSpeed / math.Abs(w)
			w *= ratio
			sim.isSpeedCapped = true
		}

		state.vx, state.vy = vx, vy
		state.w = w
	}
}

func BenchmarkIntegrateF64(b *testing.B) {
	sims := make([]f64BodySim, benchBodyCount)
	states := make([]f64BodyState, benchBodyCount)
	for i := range benchBodyCount {
		sim := &sims[i]
		sim.invMass = 1
		sim.invInertia = 6
		sim.linearDamping = 0.1
		sim.angularDamping = 0.1
		sim.gravityScale = 1
		state := &states[i]
		state.vx = float64(i % 7)
		state.vy = float64(i % 5)
		state.w = 0.25
	}

	dt := 1.0 / 60.0
	h := dt / 4
	b.ResetTimer()
	for range b.N {
		integrateVelocitiesF64(sims, states, 0, -10, h, 60, 400)
	}
}

// integratePositionsF64 mirrors integratePositionsTask line by line: the
// rotation integration advances by radians and normalizes.
func integratePositionsF64(states []f64BodyState, h float64) {
	for i := range states {
		state := &states[i]

		deltaAngle := h * state.w
		c := state.dqc - deltaAngle*state.dqs
		s := state.dqs + deltaAngle*state.dqc
		mag := math.Sqrt(c*c + s*s)
		invMag := 0.0
		if mag > 0 {
			invMag = 1 / mag
		}
		state.dqc, state.dqs = c*invMag, s*invMag

		state.dpx += h * state.vx
		state.dpy += h * state.vy
	}
}

// finalizeF64 mirrors finalizeBodiesTask line by line: the transform update,
// the sleep arithmetic and the bounds refresh.
func finalizeF64(sims []f64BodySim, states []f64BodyState, shapes []f64Shape, dt, invDt float64) {
	const speculative = 4 * 0.005
	const margin = 0.05

	for i := range sims {
		sim := &sims[i]
		state := &states[i]

		sim.cx += state.dpx
		sim.cy += state.dpy

		c := state.dqc*sim.qc - state.dqs*sim.qs
		s := state.dqs*sim.qc + state.dqc*sim.qs
		mag := math.Sqrt(c*c + s*s)
		invMag := 0.0
		if mag > 0 {
			invMag = 1 / mag
		}
		sim.qc, sim.qs = c*invMag, s*invMag

		maxVelocity := math.Sqrt(state.vx*state.vx+state.vy*state.vy) + math.Abs(state.w)*sim.maxExtent
		maxDeltaPosition := math.Sqrt(state.dpx*state.dpx+state.dpy*state.dpy) + math.Abs(state.dqs)*sim.maxExtent
		sleepVelocity := math.Max(maxVelocity, 0.5*invDt*maxDeltaPosition)

		state.dpx, state.dpy = 0, 0
		state.dqc, state.dqs = 1, 0

		sim.px = sim.cx - (sim.qc*sim.lcx - sim.qs*sim.lcy)
		sim.py = sim.cy - (sim.qs*sim.lcx + sim.qc*sim.lcy)

		sim.forceX, sim.forceY = 0, 0
		sim.torque = 0
		sim.isSpeedCapped = false

		if sleepVelocity > sim.sleepThreshold {
			sim.sleepTime = 0
		} else {
			sim.sleepTime += dt
		}
		sim.c0x, sim.c0y = sim.cx, sim.cy
		sim.r0c, sim.r0s = sim.qc, sim.qs

		shape := &shapes[i]
		lx, ly := math.Inf(1), math.Inf(1)
		ux, uy := math.Inf(-1), math.Inf(-1)
		for _, v := range shape.verts {
			x := sim.px + sim.qc*v[0] - sim.qs*v[1]
			y := sim.py + sim.qs*v[0] + sim.qc*v[1]
			lx = math.Min(lx, x)
			ly = math.Min(ly, y)
			ux = math.Max(ux, x)
			uy = math.Max(uy, y)
		}
		shape.aabb = [4]float64{lx - speculative, ly - speculative, ux + speculative, uy + speculative}

		if shape.aabb[0] < shape.fat[0] || shape.aabb[1] < shape.fat[1] ||
			shape.fat[2] < shape.aabb[2] || shape.fat[3] < shape.aabb[3] {
			shape.fat = [4]float64{
				shape.aabb[0] - margin, shape.aabb[1] - margin,
				shape.aabb[2] + margin, shape.aabb[3] + margin,
			}
		}
	}
}

// stepF64 mirrors the solve pipeline of Step: the sub-step loop and one
// finalize pass.
func stepF64(sims []f64BodySim, states []f64BodyState, shapes []f64Shape, dt float64, subStepCount int) {
	h := dt / float64(subStepCount)
	invDt := 1 / dt
	for range subStepCount {
		integrateVelocitiesF64(sims, states, 0, -10, h, invDt, 400)
		integratePositionsF64(states, h)
	}
	finalizeF64(sims, states, shapes, dt, invDt)
}

func BenchmarkStep(b *testing.B) {
	def := DefaultWorldDef()
	def.WorkerCount = *workersFlag
	worldId := CreateWorld(&def)
	defer DestroyWorld(worldId)

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QOne())
	for i := range benchBodyCount {
		bodyDef.Position = ToPos(Vec2{X: QFromInt(i * 3), Y: QFromInt(i % 16)})
		bodyId := CreateBody(worldId, &bodyDef)
		CreatePolygonShape(bodyId, &shapeDef, &box)
	}

	dt := QOne().Div(QFromInt(60))
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		worldId.Step(dt, 4)
	}
}

// BenchmarkStepF64 runs the float64 mirror of the whole pipeline over the
// same world shape as BenchmarkStep: 1024 free unit boxes under gravity.
func BenchmarkStepF64(b *testing.B) {
	sims := make([]f64BodySim, benchBodyCount)
	states := make([]f64BodyState, benchBodyCount)
	shapes := make([]f64Shape, benchBodyCount)
	for i := range benchBodyCount {
		sim := &sims[i]
		// A 2 by 2 unit box with density 1: mass 4, inertia 8/3.
		sim.invMass = 0.25
		sim.invInertia = 0.375
		sim.gravityScale = 1
		sim.qc = 1
		sim.px = float64(i * 3)
		sim.py = float64(i % 16)
		sim.cx, sim.cy = sim.px, sim.py
		sim.maxExtent = math.Sqrt2
		sim.sleepThreshold = 0.05

		states[i].dqc = 1

		shapes[i].verts = [4][2]float64{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}
	}

	dt := 1.0 / 60.0
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		stepF64(sims, states, shapes, dt, 4)
	}
}

// f64Polygon mirrors the Polygon fields that the collider reads.
type f64Polygon struct {
	verts  [8][2]float64
	norms  [8][2]float64
	radius float64
	count  int
}

// f64Manifold mirrors the manifold fields that the collider writes.
type f64Manifold struct {
	nx, ny  float64
	point   [2][2]float64
	anchorA [2][2]float64
	anchorB [2][2]float64
	sep     [2]float64
	ids     [2]uint16
	count   int

	nimp, timp, tnimp, nvel [2]float64
	persisted               [2]bool
	rolling                 float64
}

func makeBoxF64(h float64) f64Polygon {
	return f64Polygon{
		verts: [8][2]float64{{-h, -h}, {h, -h}, {h, h}, {-h, h}},
		norms: [8][2]float64{{0, -1}, {1, 0}, {0, 1}, {-1, 0}},
		count: 4,
	}
}

// segmentDistanceF64 mirrors SegmentDistance line by line and returns the
// fractions, the closest points and the squared distance.
func segmentDistanceF64(p1x, p1y, q1x, q1y, p2x, p2y, q2x, q2y float64) (f1, f2, c1x, c1y, c2x, c2y, distSq float64) {
	d1x, d1y := q1x-p1x, q1y-p1y
	d2x, d2y := q2x-p2x, q2y-p2y
	rx, ry := p1x-p2x, p1y-p2y
	dd1 := d1x*d1x + d1y*d1y
	dd2 := d2x*d2x + d2y*d2y
	rd1 := rx*d1x + ry*d1y
	rd2 := rx*d2x + ry*d2y

	clamp := func(v float64) float64 {
		return math.Max(0, math.Min(1, v))
	}

	if dd1 == 0 || dd2 == 0 {
		if dd1 != 0 {
			f1 = clamp(-rd1 / dd1)
		} else if dd2 != 0 {
			f2 = clamp(rd2 / dd2)
		}
	} else {
		d12 := d1x*d2x + d1y*d2y
		denominator := dd1*dd2 - d12*d12

		if denominator != 0 {
			f1 = clamp((d12*rd2 - rd1*dd2) / denominator)
		}

		f2 = (d12*f1 + rd2) / dd2

		if f2 < 0 {
			f2 = 0
			f1 = clamp(-rd1 / dd1)
		} else if f2 > 1 {
			f2 = 1
			f1 = clamp((d12 - rd1) / dd1)
		}
	}

	c1x, c1y = p1x+f1*d1x, p1y+f1*d1y
	c2x, c2y = p2x+f2*d2x, p2y+f2*d2y
	dx, dy := c2x-c1x, c2y-c1y
	distSq = dx*dx + dy*dy
	return
}

// findMaxSeparationF64 mirrors findMaxSeparation line by line.
func findMaxSeparationF64(poly1, poly2 *f64Polygon) (float64, int) {
	bestIndex := 0
	maxSeparation := math.Inf(-1)
	for i := range poly1.count {
		nx, ny := poly1.norms[i][0], poly1.norms[i][1]
		v1x, v1y := poly1.verts[i][0], poly1.verts[i][1]

		si := math.Inf(1)
		for j := range poly2.count {
			sij := nx*(poly2.verts[j][0]-v1x) + ny*(poly2.verts[j][1]-v1y)
			if sij < si {
				si = sij
			}
		}

		if si > maxSeparation {
			maxSeparation = si
			bestIndex = i
		}
	}
	return maxSeparation, bestIndex
}

// clipPolygonsF64 mirrors clipPolygons line by line.
func clipPolygonsF64(polyA, polyB *f64Polygon, edgeA, edgeB int, flip bool) f64Manifold {
	var manifold f64Manifold

	var poly1, poly2 *f64Polygon
	var i11, i12, i21, i22 int

	if flip {
		poly1, poly2 = polyB, polyA
		i11 = edgeB
		if edgeB+1 < polyB.count {
			i12 = edgeB + 1
		}
		i21 = edgeA
		if edgeA+1 < polyA.count {
			i22 = edgeA + 1
		}
	} else {
		poly1, poly2 = polyA, polyB
		i11 = edgeA
		if edgeA+1 < polyA.count {
			i12 = edgeA + 1
		}
		i21 = edgeB
		if edgeB+1 < polyB.count {
			i22 = edgeB + 1
		}
	}

	nx, ny := poly1.norms[i11][0], poly1.norms[i11][1]

	v11x, v11y := poly1.verts[i11][0], poly1.verts[i11][1]
	v12x, v12y := poly1.verts[i12][0], poly1.verts[i12][1]
	v21x, v21y := poly2.verts[i21][0], poly2.verts[i21][1]
	v22x, v22y := poly2.verts[i22][0], poly2.verts[i22][1]

	tx, ty := -ny, nx

	lower1 := 0.0
	upper1 := (v12x-v11x)*tx + (v12y-v11y)*ty

	upper2 := (v21x-v11x)*tx + (v21y-v11y)*ty
	lower2 := (v22x-v11x)*tx + (v22y-v11y)*ty

	if upper2 < lower1 || upper1 < lower2 {
		return manifold
	}

	vLx, vLy := v22x, v22y
	if lower2 < lower1 && upper2-lower2 > 0 {
		f := (lower1 - lower2) / (upper2 - lower2)
		vLx, vLy = v22x+f*(v21x-v22x), v22y+f*(v21y-v22y)
	}

	vUx, vUy := v21x, v21y
	if upper2 > upper1 && upper2-lower2 > 0 {
		f := (upper1 - lower2) / (upper2 - lower2)
		vUx, vUy = v22x+f*(v21x-v22x), v22y+f*(v21y-v22y)
	}

	separationLower := (vLx-v11x)*nx + (vLy-v11y)*ny
	separationUpper := (vUx-v11x)*nx + (vUy-v11y)*ny

	r1 := poly1.radius
	r2 := poly2.radius

	vLx += 0.5 * (r1 - r2 - separationLower) * nx
	vLy += 0.5 * (r1 - r2 - separationLower) * ny
	vUx += 0.5 * (r1 - r2 - separationUpper) * nx
	vUy += 0.5 * (r1 - r2 - separationUpper) * ny

	radius := r1 + r2

	if !flip {
		manifold.nx, manifold.ny = nx, ny
		manifold.anchorA[0] = [2]float64{vLx, vLy}
		manifold.sep[0] = separationLower - radius
		manifold.ids[0] = makeId(i11, i22)
		manifold.anchorA[1] = [2]float64{vUx, vUy}
		manifold.sep[1] = separationUpper - radius
		manifold.ids[1] = makeId(i12, i21)
		manifold.count = 2
	} else {
		manifold.nx, manifold.ny = -nx, -ny
		manifold.anchorA[0] = [2]float64{vUx, vUy}
		manifold.sep[0] = separationUpper - radius
		manifold.ids[0] = makeId(i21, i12)
		manifold.anchorA[1] = [2]float64{vLx, vLy}
		manifold.sep[1] = separationLower - radius
		manifold.ids[1] = makeId(i22, i11)
		manifold.count = 2
	}

	return manifold
}

// collidePolygonsF64 mirrors CollidePolygons line by line, with the same
// origin shift and the same branch structure.
func collidePolygonsF64(polygonA *f64Polygon, aPx, aPy, aQc, aQs float64, polygonB *f64Polygon, bPx, bPy, bQc, bQs float64) f64Manifold {
	const linearSlopF64 = 0.005
	const speculativeF64 = 4 * linearSlopF64

	originX, originY := polygonA.verts[0][0], polygonA.verts[0][1]

	// Shift polygon A to the origin.
	sfPx := aPx + aQc*originX - aQs*originY
	sfPy := aPy + aQs*originX + aQc*originY

	// xf = InvMulTransforms(sfA, xfB)
	xfQc := aQc*bQc + aQs*bQs
	xfQs := aQc*bQs - aQs*bQc
	dxp, dyp := bPx-sfPx, bPy-sfPy
	xfPx := aQc*dxp + aQs*dyp
	xfPy := -aQs*dxp + aQc*dyp

	var localPolyA f64Polygon
	localPolyA.count = polygonA.count
	localPolyA.radius = polygonA.radius
	localPolyA.norms[0] = polygonA.norms[0]
	for i := 1; i < localPolyA.count; i++ {
		localPolyA.verts[i] = [2]float64{polygonA.verts[i][0] - originX, polygonA.verts[i][1] - originY}
		localPolyA.norms[i] = polygonA.norms[i]
	}

	var localPolyB f64Polygon
	localPolyB.count = polygonB.count
	localPolyB.radius = polygonB.radius
	for i := range localPolyB.count {
		vx, vy := polygonB.verts[i][0], polygonB.verts[i][1]
		localPolyB.verts[i] = [2]float64{xfPx + xfQc*vx - xfQs*vy, xfPy + xfQs*vx + xfQc*vy}
		nx, ny := polygonB.norms[i][0], polygonB.norms[i][1]
		localPolyB.norms[i] = [2]float64{xfQc*nx - xfQs*ny, xfQs*nx + xfQc*ny}
	}

	separationA, edgeA := findMaxSeparationF64(&localPolyA, &localPolyB)
	separationB, edgeB := findMaxSeparationF64(&localPolyB, &localPolyA)

	radius := localPolyA.radius + localPolyB.radius

	if separationA > speculativeF64+radius || separationB > speculativeF64+radius {
		return f64Manifold{}
	}

	var flip bool
	if separationA >= separationB {
		flip = false
		sdx, sdy := localPolyA.norms[edgeA][0], localPolyA.norms[edgeA][1]

		edgeB = 0
		minDot := math.Inf(1)
		for i := range localPolyB.count {
			dot := sdx*localPolyB.norms[i][0] + sdy*localPolyB.norms[i][1]
			if dot < minDot {
				minDot = dot
				edgeB = i
			}
		}
	} else {
		flip = true
		sdx, sdy := localPolyB.norms[edgeB][0], localPolyB.norms[edgeB][1]

		edgeA = 0
		minDot := math.Inf(1)
		for i := range localPolyA.count {
			dot := sdx*localPolyA.norms[i][0] + sdy*localPolyA.norms[i][1]
			if dot < minDot {
				minDot = dot
				edgeA = i
			}
		}
	}

	var manifold f64Manifold

	const slopBias = 0.1 * linearSlopF64
	if separationA > slopBias || separationB > slopBias {
		// The edges are disjoint.
		i11 := edgeA
		i12 := 0
		if edgeA+1 < localPolyA.count {
			i12 = edgeA + 1
		}
		i21 := edgeB
		i22 := 0
		if edgeB+1 < localPolyB.count {
			i22 = edgeB + 1
		}

		v11 := localPolyA.verts[i11]
		v12 := localPolyA.verts[i12]
		v21 := localPolyB.verts[i21]
		v22 := localPolyB.verts[i22]

		f1, f2, c1x, c1y, c2x, c2y, distSq := segmentDistanceF64(
			v11[0], v11[1], v12[0], v12[1], v21[0], v21[1], v22[0], v22[1])
		_, _, _, _ = c1x, c1y, c2x, c2y

		distance := math.Sqrt(distSq)
		separation := distance - radius

		if distance-radius > speculativeF64 {
			return manifold
		}

		manifold = clipPolygonsF64(&localPolyA, &localPolyB, edgeA, edgeB, flip)

		minSeparation := math.Inf(1)
		for i := range manifold.count {
			minSeparation = math.Min(minSeparation, manifold.sep[i])
		}

		if minSeparation > separation+slopBias {
			vertexVertex := func(ax, ay, bx, by float64, id uint16) {
				invDistance := 1 / distance
				nx := (bx - ax) * invDistance
				ny := (by - ay) * invDistance

				c1x := ax + localPolyA.radius*nx
				c1y := ay + localPolyA.radius*ny
				c2x := bx - localPolyB.radius*nx
				c2y := by - localPolyB.radius*ny

				manifold.nx, manifold.ny = nx, ny
				manifold.anchorA[0] = [2]float64{0.5 * (c1x + c2x), 0.5 * (c1y + c2y)}
				manifold.sep[0] = distance - radius
				manifold.ids[0] = id
				manifold.count = 1
			}
			if f1 == 0 && f2 == 0 {
				vertexVertex(v11[0], v11[1], v21[0], v21[1], makeId(i11, i21))
			} else if f1 == 0 && f2 == 1 {
				vertexVertex(v11[0], v11[1], v22[0], v22[1], makeId(i11, i22))
			} else if f1 == 1 && f2 == 0 {
				vertexVertex(v12[0], v12[1], v21[0], v21[1], makeId(i12, i21))
			} else if f1 == 1 && f2 == 1 {
				vertexVertex(v12[0], v12[1], v22[0], v22[1], makeId(i12, i22))
			}
		}
	} else {
		// The polygons overlap.
		manifold = clipPolygonsF64(&localPolyA, &localPolyB, edgeA, edgeB, flip)
	}

	// Convert the manifold to world space.
	if manifold.count > 0 {
		nx, ny := manifold.nx, manifold.ny
		manifold.nx = aQc*nx - aQs*ny
		manifold.ny = aQs*nx + aQc*ny
		for i := range manifold.count {
			ax := manifold.anchorA[i][0] + originX
			ay := manifold.anchorA[i][1] + originY
			anchorAX := aQc*ax - aQs*ay
			anchorAY := aQs*ax + aQc*ay
			manifold.anchorA[i] = [2]float64{anchorAX, anchorAY}
			manifold.anchorB[i] = [2]float64{anchorAX + aPx - bPx, anchorAY + aPy - bPy}
			manifold.point[i] = [2]float64{aPx + anchorAX, aPy + anchorAY}
		}
	}

	return manifold
}

// BenchmarkCollidePolygonsQ measures the dominant contact pattern: two unit
// boxes on the overlap branch of the clip path.
func BenchmarkCollidePolygonsQ(b *testing.B) {
	boxA := MakeSquare(QOne())
	boxB := MakeSquare(QOne())
	xfA := TransformIdentity()
	xfB := Transform{P: Vec2{Y: QMustParse("1.5")}, Q: RotIdentity()}

	xf := InvMulTransforms(xfA, xfB)

	var result LocalManifold
	b.ResetTimer()
	for range b.N {
		result = CollidePolygons(&boxA, &boxB, xf)
	}
	runtime.KeepAlive(result)
	if result.PointCount == 0 {
		b.Fatal("the boxes did not collide")
	}
}

// BenchmarkCollidePolygonsF64 runs the float64 mirror over the same boxes.
func BenchmarkCollidePolygonsF64(b *testing.B) {
	boxA := makeBoxF64(1)
	boxB := makeBoxF64(1)

	var result f64Manifold
	b.ResetTimer()
	for range b.N {
		result = collidePolygonsF64(&boxA, 0, 0, 1, 0, &boxB, 0, 1.5, 1, 0)
	}
	runtime.KeepAlive(result)
	if result.count == 0 {
		b.Fatal("the boxes did not collide")
	}
}

// The pyramid composite exercises the broadphase, the collide block and
// the contact stages over a settled stack of unit boxes on a static
// ground. Sleep stays off so the stack keeps solving.

const pyramidRows = 20

// pyramidCenters lists the box centers of a pyramid in half units. Row r
// holds rows-r boxes centered on x = 0, and the ground surface is y = 0.
func pyramidCenters(rows int) [][2]int {
	var centers [][2]int
	for r := range rows {
		count := rows - r
		for col := range count {
			centers = append(centers, [2]int{2*col - (count - 1), 2*r + 1})
		}
	}
	return centers
}

// buildPyramid creates the ground and the boxes of a pyramid and returns
// the top box.
func buildPyramid(worldId WorldId, rows int) BodyId {
	half := QHalf()
	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: half.Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(rows), half)
	CreatePolygonShape(groundId, &shapeDef, &ground)

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	box := MakeSquare(half)
	var bodyId BodyId
	for _, c := range pyramidCenters(rows) {
		bodyDef.Position = ToPos(Vec2{X: half.Mul(QFromInt(c[0])), Y: half.Mul(QFromInt(c[1]))})
		bodyId = CreateBody(worldId, &bodyDef)
		CreatePolygonShape(bodyId, &shapeDef, &box)
	}
	return bodyId
}

func BenchmarkStepPyramid(b *testing.B) {
	def := DefaultWorldDef()
	def.WorkerCount = *workersFlag
	def.EnableSleep = false
	worldId := CreateWorld(&def)
	defer DestroyWorld(worldId)
	buildPyramid(worldId, pyramidRows)
	w := getWorldFromId(worldId)

	dt := QOne().Div(QFromInt(60))
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		worldId.Step(dt, 4)
	}
	b.StopTimer()
	if len(w.contacts) == 0 || len(w.constraintGraph.colors[0].contactSims) == 0 {
		b.Fatal("the pyramid lost its contacts")
	}
}

// buildPyramidWithSensors lays out the same pyramid as buildPyramid, plus
// sensorCount wide static sensors over the ground and sensor events on the
// boxes.
func buildPyramidWithSensors(worldId WorldId, rows, sensorCount int) {
	half := QHalf()
	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: half.Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(rows), half)
	CreatePolygonShape(groundId, &shapeDef, &ground)

	sensorShapeDef := DefaultShapeDef()
	sensorShapeDef.IsSensor = true
	sensorShapeDef.EnableSensorEvents = true
	sensor := MakeBox(QFromInt(rows), QMustParse("0.05"))
	for range sensorCount {
		sensorDef := DefaultBodyDef()
		sensorId := CreateBody(worldId, &sensorDef)
		CreatePolygonShape(sensorId, &sensorShapeDef, &sensor)
	}

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	boxShapeDef := DefaultShapeDef()
	boxShapeDef.EnableSensorEvents = true
	box := MakeSquare(half)
	for _, c := range pyramidCenters(rows) {
		bodyDef.Position = ToPos(Vec2{X: half.Mul(QFromInt(c[0])), Y: half.Mul(QFromInt(c[1]))})
		bodyId := CreateBody(worldId, &bodyDef)
		CreatePolygonShape(bodyId, &boxShapeDef, &box)
	}
}

// BenchmarkStepSensors measures the added cost of a sensor pass over the
// pyramid scene: the sensor system tests every eligible box against the
// sensor's fattened bounds each step.
func BenchmarkStepSensors(b *testing.B) {
	stepInParallel(b)
	def := DefaultWorldDef()
	def.WorkerCount = *workersFlag
	def.EnableSleep = false
	worldId := CreateWorld(&def)
	defer DestroyWorld(worldId)
	buildPyramidWithSensors(worldId, pyramidRows, 1)

	dt := QOne().Div(QFromInt(60))

	// Warm up so the stack has settled and every buffer has grown.
	for range 120 {
		worldId.Step(dt, 4)
	}

	var events SensorEvents
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		worldId.Step(dt, 4)
		events = worldId.GetSensorEvents()
	}
	runtime.KeepAlive(events)
}

// f64Softness mirrors softness.
type f64Softness struct {
	biasRate, massScale, impulseScale float64
}

// makeSoftF64 mirrors makeSoft line by line, with the same divisions.
func makeSoftF64(hertz, zeta, h float64) f64Softness {
	if hertz == 0 {
		return f64Softness{}
	}
	omega := 2 * math.Pi * hertz
	a1 := 2*zeta + h*omega
	a2 := h * omega * a1
	return f64Softness{
		biasRate:     omega / a1,
		massScale:    a2 / (1 + a2),
		impulseScale: 1 / (1 + a2),
	}
}

// f64Contact mirrors the contact sim fields that the collide block and the
// solver read. A static side keeps the index -1.
type f64Contact struct {
	indexA, indexB int
	shapeA, shapeB *f64Shape
	polyA, polyB   *f64Polygon
	manifold       f64Manifold
	friction       float64
	restitution    float64
	touching       bool
}

// f64ConstraintPoint mirrors contactConstraintPoint.
type f64ConstraintPoint struct {
	rax, ray, rbx, rby float64
	baseSeparation     float64
	relativeVelocity   float64
	normalImpulse      float64
	tangentImpulse     float64
	totalNormalImpulse float64
	normalMass         float64
	tangentMass        float64
}

// f64Constraint mirrors contactConstraint.
type f64Constraint struct {
	indexA, indexB     int
	points             [2]f64ConstraintPoint
	nx, ny             float64
	invMassA, invMassB float64
	invIA, invIB       float64
	friction           float64
	restitution        float64
	rollingMass        float64
	rollingImpulse     float64
	softness           f64Softness
	pointCount         int
}

// f64Pyramid holds the mirror world: the dynamic boxes, the ground shape and
// the contact list. The mirror keeps one constraint list instead of the
// graph colors; the order inside a step does not change the arithmetic.
type f64Pyramid struct {
	sims        []f64BodySim
	states      []f64BodyState
	shapes      []f64Shape
	groundShape f64Shape
	groundPoly  f64Polygon
	boxPoly     f64Polygon
	contacts    []f64Contact
	constraints []f64Constraint
	dummyState  f64BodyState
	broadPhase  *f64BroadPhase
}

// makeBoxWHF64 mirrors MakeBox.
func makeBoxWHF64(hw, hh float64) f64Polygon {
	return f64Polygon{
		verts: [8][2]float64{{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}},
		norms: [8][2]float64{{0, -1}, {1, 0}, {0, 1}, {-1, 0}},
		count: 4,
	}
}

// pose returns the transform and the center offset of a body. The static
// side is the ground at the origin with the identity rotation.
func (p *f64Pyramid) pose(index int) (px, py, qc, qs, ox, oy float64) {
	if index < 0 {
		return 0, -0.5, 1, 0, 0, 0
	}
	sim := &p.sims[index]
	ox = sim.qc*sim.lcx - sim.qs*sim.lcy
	oy = sim.qs*sim.lcx + sim.qc*sim.lcy
	return sim.px, sim.py, sim.qc, sim.qs, ox, oy
}

// updateContactF64 mirrors updateContact: the new manifold, the material
// mix, the anchor shift and the warm-start match by id.
func (p *f64Pyramid) updateContactF64(c *f64Contact) bool {
	oldManifold := c.manifold

	aPx, aPy, aQc, aQs, aOx, aOy := p.pose(c.indexA)
	bPx, bPy, bQc, bQs, bOx, bOy := p.pose(c.indexB)
	c.manifold = collidePolygonsF64(c.polyA, aPx, aPy, aQc, aQs, c.polyB, bPx, bPy, bQc, bQs)

	c.friction = math.Sqrt(0.6 * 0.6)
	c.restitution = math.Max(0, 0)

	pointCount := c.manifold.count
	touching := pointCount > 0

	if pointCount > 0 {
		c.manifold.rolling = oldManifold.rolling
	}

	for i := range pointCount {
		c.manifold.anchorA[i][0] -= aOx
		c.manifold.anchorA[i][1] -= aOy
		c.manifold.anchorB[i][0] -= bOx
		c.manifold.anchorB[i][1] -= bOy

		c.manifold.nimp[i] = 0
		c.manifold.timp[i] = 0
		c.manifold.tnimp[i] = 0
		c.manifold.nvel[i] = 0
		c.manifold.persisted[i] = false

		for j := range oldManifold.count {
			if oldManifold.ids[j] == c.manifold.ids[i] {
				c.manifold.nimp[i] = oldManifold.nimp[j]
				c.manifold.timp[i] = oldManifold.timp[j]
				c.manifold.persisted[i] = true

				oldManifold.nimp[j] = 0
				oldManifold.timp[j] = 0
				break
			}
		}
	}

	c.touching = touching
	return touching
}

// collideF64 mirrors collide for one worker: the fat bounds test, the
// manifold update and the removal of a disjoint pair. The island and graph
// moves of a touch transition are integer bookkeeping and stay out.
func (p *f64Pyramid) collideF64() {
	contacts := p.contacts
	for i := 0; i < len(contacts); {
		c := &contacts[i]
		fa := c.shapeA.fat
		fb := c.shapeB.fat
		overlap := !(fb[0] > fa[2] || fb[1] > fa[3] || fa[0] > fb[2] || fa[1] > fb[3])
		if !overlap {
			contacts[i] = contacts[len(contacts)-1]
			contacts = contacts[:len(contacts)-1]
			continue
		}
		p.updateContactF64(c)
		i++
	}
	p.contacts = contacts
}

func (p *f64Pyramid) stateOf(index int) *f64BodyState {
	if index < 0 {
		return &p.dummyState
	}
	return &p.states[index]
}

// prepareContactsF64 mirrors prepareContacts over the touching contacts and
// returns the constraint count.
func (p *f64Pyramid) prepareContactsF64(contactSoftness, staticSoftness f64Softness) int {
	n := 0
	for i := range p.contacts {
		cs := &p.contacts[i]
		if !cs.touching {
			continue
		}
		manifold := &cs.manifold
		pointCount := manifold.count

		constraint := &p.constraints[n]
		n++
		constraint.indexA = cs.indexA
		constraint.indexB = cs.indexB
		constraint.nx, constraint.ny = manifold.nx, manifold.ny
		constraint.friction = cs.friction
		constraint.restitution = cs.restitution
		constraint.rollingImpulse = manifold.rolling
		constraint.pointCount = pointCount

		vAx, vAy, wA := 0.0, 0.0, 0.0
		mA, iA := 0.0, 0.0
		if cs.indexA >= 0 {
			stateA := &p.states[cs.indexA]
			vAx, vAy = stateA.vx, stateA.vy
			wA = stateA.w
			mA, iA = p.sims[cs.indexA].invMass, p.sims[cs.indexA].invInertia
		}
		vBx, vBy, wB := 0.0, 0.0, 0.0
		mB, iB := 0.0, 0.0
		if cs.indexB >= 0 {
			stateB := &p.states[cs.indexB]
			vBx, vBy = stateB.vx, stateB.vy
			wB = stateB.w
			mB, iB = p.sims[cs.indexB].invMass, p.sims[cs.indexB].invInertia
		}

		if cs.indexA < 0 || cs.indexB < 0 {
			constraint.softness = staticSoftness
		} else {
			constraint.softness = contactSoftness
		}

		constraint.invMassA, constraint.invIA = mA, iA
		constraint.invMassB, constraint.invIB = mB, iB

		k := iA + iB
		constraint.rollingMass = 0
		if k > 0 {
			constraint.rollingMass = 1 / k
		}

		nx, ny := constraint.nx, constraint.ny
		tx, ty := ny, -nx

		for j := range pointCount {
			cp := &constraint.points[j]

			cp.normalImpulse = manifold.nimp[j]
			cp.tangentImpulse = manifold.timp[j]
			cp.totalNormalImpulse = 0

			rax, ray := manifold.anchorA[j][0], manifold.anchorA[j][1]
			rbx, rby := manifold.anchorB[j][0], manifold.anchorB[j][1]
			cp.rax, cp.ray = rax, ray
			cp.rbx, cp.rby = rbx, rby
			cp.baseSeparation = manifold.sep[j] - ((rbx-rax)*nx + (rby-ray)*ny)

			rnA := rax*ny - ray*nx
			rnB := rbx*ny - rby*nx
			kNormal := mA + mB + iA*rnA*rnA + iB*rnB*rnB
			cp.normalMass = 0
			if kNormal > 0 {
				cp.normalMass = 1 / kNormal
			}

			rtA := rax*ty - ray*tx
			rtB := rbx*ty - rby*tx
			kTangent := mA + mB + iA*rtA*rtA + iB*rtB*rtB
			cp.tangentMass = 0
			if kTangent > 0 {
				cp.tangentMass = 1 / kTangent
			}

			vrAx, vrAy := vAx-wA*ray, vAy+wA*rax
			vrBx, vrBy := vBx-wB*rby, vBy+wB*rbx
			cp.relativeVelocity = nx*(vrBx-vrAx) + ny*(vrBy-vrAy)
		}
	}
	return n
}

// warmStartContactsF64 mirrors warmStartContacts.
func (p *f64Pyramid) warmStartContactsF64(count int) {
	for i := range count {
		constraint := &p.constraints[i]
		stateA := p.stateOf(constraint.indexA)
		stateB := p.stateOf(constraint.indexB)

		vAx, vAy := stateA.vx, stateA.vy
		wA := stateA.w
		vBx, vBy := stateB.vx, stateB.vy
		wB := stateB.w

		mA, iA := constraint.invMassA, constraint.invIA
		mB, iB := constraint.invMassB, constraint.invIB

		nx, ny := constraint.nx, constraint.ny
		tx, ty := ny, -nx

		for j := range constraint.pointCount {
			cp := &constraint.points[j]
			rax, ray := cp.rax, cp.ray
			rbx, rby := cp.rbx, cp.rby

			Px := nx*cp.normalImpulse + tx*cp.tangentImpulse
			Py := ny*cp.normalImpulse + ty*cp.tangentImpulse
			wA -= iA * (rax*Py - ray*Px)
			vAx, vAy = vAx-mA*Px, vAy-mA*Py
			wB += iB * (rbx*Py - rby*Px)
			vBx, vBy = vBx+mB*Px, vBy+mB*Py
		}

		wA -= iA * constraint.rollingImpulse
		wB += iB * constraint.rollingImpulse

		stateA.vx, stateA.vy = vAx, vAy
		stateA.w = wA
		stateB.vx, stateB.vy = vBx, vBy
		stateB.w = wB
	}
}

// solveContactsF64 mirrors solveContacts.
func (p *f64Pyramid) solveContactsF64(count int, invH, pushout float64, useBias bool) {
	for i := range count {
		constraint := &p.constraints[i]
		mA, iA := constraint.invMassA, constraint.invIA
		mB, iB := constraint.invMassB, constraint.invIB

		stateA := p.stateOf(constraint.indexA)
		stateB := p.stateOf(constraint.indexB)
		vAx, vAy := stateA.vx, stateA.vy
		wA := stateA.w
		dqAc, dqAs := stateA.dqc, stateA.dqs

		vBx, vBy := stateB.vx, stateB.vy
		wB := stateB.w
		dqBc, dqBs := stateB.dqc, stateB.dqs

		dpx, dpy := stateB.dpx-stateA.dpx, stateB.dpy-stateA.dpy

		nx, ny := constraint.nx, constraint.ny
		tx, ty := ny, -nx
		friction := constraint.friction
		soft := constraint.softness

		pointCount := constraint.pointCount
		totalNormalImpulse := 0.0

		for j := range pointCount {
			cp := &constraint.points[j]
			rax, ray := cp.rax, cp.ray
			rbx, rby := cp.rbx, cp.rby

			prBx := dqBc*rbx - dqBs*rby
			prBy := dqBs*rbx + dqBc*rby
			prAx := dqAc*rax - dqAs*ray
			prAy := dqAs*rax + dqAc*ray
			dsx, dsy := dpx+prBx-prAx, dpy+prBy-prAy
			s := cp.baseSeparation + dsx*nx + dsy*ny

			velocityBias := 0.0
			massScale := 1.0
			impulseScale := 0.0
			if s > 0 {
				velocityBias = s * invH
			} else if useBias {
				velocityBias = math.Max(soft.biasRate*s, -pushout)
				massScale = soft.massScale
				impulseScale = soft.impulseScale
			}

			vrAx, vrAy := vAx-wA*ray, vAy+wA*rax
			vrBx, vrBy := vBx-wB*rby, vBy+wB*rbx
			vn := (vrBx-vrAx)*nx + (vrBy-vrAy)*ny

			impulse := -cp.normalMass*massScale*(vn+velocityBias) - impulseScale*cp.normalImpulse

			newImpulse := math.Max(cp.normalImpulse+impulse, 0)
			impulse = newImpulse - cp.normalImpulse
			cp.normalImpulse = newImpulse
			cp.totalNormalImpulse += newImpulse
			totalNormalImpulse += newImpulse

			Px, Py := nx*impulse, ny*impulse
			vAx, vAy = vAx-mA*Px, vAy-mA*Py
			wA -= iA * (rax*Py - ray*Px)
			vBx, vBy = vBx+mB*Px, vBy+mB*Py
			wB += iB * (rbx*Py - rby*Px)
		}

		for j := range pointCount {
			cp := &constraint.points[j]
			rax, ray := cp.rax, cp.ray
			rbx, rby := cp.rbx, cp.rby

			vrBx, vrBy := vBx-wB*rby, vBy+wB*rbx
			vrAx, vrAy := vAx-wA*ray, vAy+wA*rax

			vt := (vrBx-vrAx)*tx + (vrBy-vrAy)*ty

			impulse := cp.tangentMass * -vt

			maxFriction := friction * cp.normalImpulse
			newImpulse := math.Max(-maxFriction, math.Min(cp.tangentImpulse+impulse, maxFriction))
			impulse = newImpulse - cp.tangentImpulse
			cp.tangentImpulse = newImpulse

			Px, Py := tx*impulse, ty*impulse
			vAx, vAy = vAx-mA*Px, vAy-mA*Py
			wA -= iA * (rax*Py - ray*Px)
			vBx, vBy = vBx+mB*Px, vBy+mB*Py
			wB += iB * (rbx*Py - rby*Px)
		}

		{
			deltaLambda := -constraint.rollingMass * (wB - wA)
			lambda := constraint.rollingImpulse
			maxLambda := 0 * totalNormalImpulse
			constraint.rollingImpulse = math.Max(-maxLambda, math.Min(lambda+deltaLambda, maxLambda))
			deltaLambda = constraint.rollingImpulse - lambda

			wA -= iA * deltaLambda
			wB += iB * deltaLambda
		}

		stateA.vx, stateA.vy = vAx, vAy
		stateA.w = wA
		stateB.vx, stateB.vy = vBx, vBy
		stateB.w = wB
	}
}

// applyRestitutionF64 mirrors applyRestitution. The pyramid has no
// restitution, so the stage returns at the first test as the Q stage does.
func (p *f64Pyramid) applyRestitutionF64(count int, threshold float64) {
	for i := range count {
		constraint := &p.constraints[i]
		restitution := constraint.restitution
		if restitution == 0 {
			continue
		}

		mA, iA := constraint.invMassA, constraint.invIA
		mB, iB := constraint.invMassB, constraint.invIB

		stateA := p.stateOf(constraint.indexA)
		stateB := p.stateOf(constraint.indexB)
		vAx, vAy := stateA.vx, stateA.vy
		wA := stateA.w
		vBx, vBy := stateB.vx, stateB.vy
		wB := stateB.w

		nx, ny := constraint.nx, constraint.ny

		for j := range constraint.pointCount {
			cp := &constraint.points[j]
			if cp.relativeVelocity > -threshold || cp.totalNormalImpulse == 0 {
				continue
			}
			rax, ray := cp.rax, cp.ray
			rbx, rby := cp.rbx, cp.rby

			vrBx, vrBy := vBx-wB*rby, vBy+wB*rbx
			vrAx, vrAy := vAx-wA*ray, vAy+wA*rax
			vn := (vrBx-vrAx)*nx + (vrBy-vrAy)*ny

			impulse := -cp.normalMass * (vn + restitution*cp.relativeVelocity)

			newImpulse := math.Max(cp.normalImpulse+impulse, 0)
			impulse = newImpulse - cp.normalImpulse
			cp.normalImpulse = newImpulse
			cp.totalNormalImpulse += impulse

			Px, Py := nx*impulse, ny*impulse
			vAx, vAy = vAx-mA*Px, vAy-mA*Py
			wA -= iA * (rax*Py - ray*Px)
			vBx, vBy = vBx+mB*Px, vBy+mB*Py
			wB += iB * (rbx*Py - rby*Px)
		}

		stateA.vx, stateA.vy = vAx, vAy
		stateA.w = wA
		stateB.vx, stateB.vy = vBx, vBy
		stateB.w = wB
	}
}

// storeImpulsesF64 mirrors storeImpulses.
func (p *f64Pyramid) storeImpulsesF64() {
	n := 0
	for i := range p.contacts {
		cs := &p.contacts[i]
		if !cs.touching {
			continue
		}
		constraint := &p.constraints[n]
		n++
		manifold := &cs.manifold
		for j := range manifold.count {
			manifold.nimp[j] = constraint.points[j].normalImpulse
			manifold.timp[j] = constraint.points[j].tangentImpulse
			manifold.tnimp[j] = constraint.points[j].totalNormalImpulse
			manifold.nvel[j] = constraint.points[j].relativeVelocity
		}
		manifold.rolling = constraint.rollingImpulse
	}
}

// stepPyramidF64 mirrors Step over the pyramid: the softness setup, the
// collide block, the sub-step loop with warm start and relax, the
// restitution, the impulse store and the finalize.
func (p *f64Pyramid) stepPyramidF64(dt float64, subStepCount int) {
	h := dt / float64(subStepCount)
	invDt := 1 / dt
	invH := 1 / h

	contactHertz := math.Min(30, 0.125*invH)
	contactSoftness := makeSoftF64(contactHertz, 10, h)
	staticSoftness := makeSoftF64(2*contactHertz, 10, h)

	// The settled stack moves no proxy, so the pair search sees an empty
	// move buffer, as Step does.
	p.broadPhase.findPairs()
	p.collideF64()
	count := p.prepareContactsF64(contactSoftness, staticSoftness)

	for range subStepCount {
		integrateVelocitiesF64(p.sims, p.states, 0, -10, h, invDt, 400)
		p.warmStartContactsF64(count)
		p.solveContactsF64(count, invH, 3, true)
		integratePositionsF64(p.states, h)
		p.solveContactsF64(count, invH, 3, false)
	}
	p.applyRestitutionF64(count, 1)
	p.storeImpulsesF64()
	finalizeF64(p.sims, p.states, p.shapes, dt, invDt)
}

// BenchmarkStepPyramidF64 runs the float64 mirror over the same pyramid as
// BenchmarkStepPyramid. The pairs come from the float64 tree mirror.
func BenchmarkStepPyramidF64(b *testing.B) {
	centers := pyramidCenters(pyramidRows)
	p := &f64Pyramid{
		broadPhase: newF64PyramidBroadPhase(),
		sims:       make([]f64BodySim, len(centers)),
		states:     make([]f64BodyState, len(centers)),
		shapes:     make([]f64Shape, len(centers)),
		groundPoly: makeBoxWHF64(pyramidRows, 0.5),
		boxPoly:    makeBoxWHF64(0.5, 0.5),
		dummyState: f64BodyState{dqc: 1},
	}
	const speculative = 4 * 0.005
	const margin = 0.05
	p.groundShape.verts = [4][2]float64{{-pyramidRows, -0.5}, {pyramidRows, -0.5}, {pyramidRows, 0.5}, {-pyramidRows, 0.5}}
	p.groundShape.aabb = [4]float64{-pyramidRows - speculative, -1 - speculative, pyramidRows + speculative, speculative}
	p.groundShape.fat = [4]float64{-pyramidRows - speculative - margin, -1 - speculative - margin, pyramidRows + speculative + margin, speculative + margin}

	for i, c := range centers {
		sim := &p.sims[i]
		// A unit box with density 1: mass 1, inertia 1/6.
		sim.invMass = 1
		sim.invInertia = 6
		sim.gravityScale = 1
		sim.qc = 1
		sim.px = 0.5 * float64(c[0])
		sim.py = 0.5 * float64(c[1])
		sim.cx, sim.cy = sim.px, sim.py
		sim.maxExtent = math.Sqrt2 / 2
		sim.sleepThreshold = 0.05
		p.states[i].dqc = 1

		shape := &p.shapes[i]
		shape.verts = [4][2]float64{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}
		shape.aabb = [4]float64{sim.px - 0.5 - speculative, sim.py - 0.5 - speculative, sim.px + 0.5 + speculative, sim.py + 0.5 + speculative}
		shape.fat = [4]float64{shape.aabb[0] - margin, shape.aabb[1] - margin, shape.aabb[2] + margin, shape.aabb[3] + margin}
	}

	// Shape 0 is the ground; shape i+1 is box i.
	p.broadPhase.onPair = func(shapeA, shapeB int) {
		if shapeA == 0 {
			p.contacts = append(p.contacts, f64Contact{indexA: -1, indexB: shapeB - 1, shapeA: &p.groundShape, shapeB: &p.shapes[shapeB-1], polyA: &p.groundPoly, polyB: &p.boxPoly})
			return
		}
		p.contacts = append(p.contacts, f64Contact{indexA: shapeA - 1, indexB: shapeB - 1, shapeA: &p.shapes[shapeA-1], shapeB: &p.shapes[shapeB-1], polyA: &p.boxPoly, polyB: &p.boxPoly})
	}
	p.broadPhase.moveAll()
	p.broadPhase.findPairs()
	p.broadPhase.onPair = nil
	p.constraints = make([]f64Constraint, len(p.contacts))

	dt := 1.0 / 60.0
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		p.stepPyramidF64(dt, 4)
	}
	b.StopTimer()
	if len(p.contacts) == 0 {
		b.Fatal("the pyramid lost its contacts")
	}
}

// The tree pair measures the dynamic tree of the broadphase: the insertion
// with the surface area heuristic and the rotations, and the query. The
// float64 mirror follows the same lines with float64 bounds; it skips the
// category bits and the enlarged flags, which are integer bookkeeping.

// f64AABB holds [lower x, lower y, upper x, upper y].
type f64AABB [4]float64

func f64Perimeter(a f64AABB) float64 {
	return 2 * ((a[2] - a[0]) + (a[3] - a[1]))
}

func f64Union(a, b f64AABB) f64AABB {
	return f64AABB{math.Min(a[0], b[0]), math.Min(a[1], b[1]), math.Max(a[2], b[2]), math.Max(a[3], b[3])}
}

func f64Overlaps(a, b f64AABB) bool {
	return !(b[0] > a[2] || b[1] > a[3] || a[0] > b[2] || a[1] > b[3])
}

func f64Center(a f64AABB) (float64, float64) {
	return 0.5 * (a[0] + a[2]), 0.5 * (a[1] + a[3])
}

// The rotation choices of the f64 mirror. The mirror keeps the v3.1 tree,
// with its per-node rotation, as a fixed cost reference.
const (
	rotateNone = iota
	rotateBF
	rotateBG
	rotateCD
	rotateCE
)

type f64TreeNode struct {
	aabb           f64AABB
	userData       uint64
	child1, child2 int32
	parent, next   int32
	height         uint16
}

type f64Tree struct {
	nodes     []f64TreeNode
	root      int
	nodeCount int
	freeList  int
}

func newF64Tree() *f64Tree {
	tree := &f64Tree{root: nullIndex, nodes: make([]f64TreeNode, 16)}
	for i := range len(tree.nodes) - 1 {
		tree.nodes[i].next = int32(i + 1)
	}
	tree.nodes[len(tree.nodes)-1].next = nullIndex
	return tree
}

// allocate mirrors allocateNode.
func (tree *f64Tree) allocate() int {
	if tree.freeList == nullIndex {
		oldCapacity := len(tree.nodes)
		nodeCapacity := oldCapacity + oldCapacity>>1
		nodes := make([]f64TreeNode, nodeCapacity)
		copy(nodes, tree.nodes[:tree.nodeCount])
		tree.nodes = nodes
		for i := tree.nodeCount; i < nodeCapacity-1; i++ {
			tree.nodes[i].next = int32(i + 1)
		}
		tree.nodes[nodeCapacity-1].next = nullIndex
		tree.freeList = tree.nodeCount
	}
	nodeIndex := tree.freeList
	node := &tree.nodes[nodeIndex]
	tree.freeList = int(node.next)
	*node = f64TreeNode{child1: nullIndex, child2: nullIndex, parent: nullIndex, next: nullIndex}
	tree.nodeCount++
	return nodeIndex
}

// findBestSibling mirrors findBestSibling line by line, with the FLT_MAX
// seed of the reference.
func (tree *f64Tree) findBestSibling(boxD f64AABB) int {
	centerDX, centerDY := f64Center(boxD)
	areaD := f64Perimeter(boxD)

	nodes := tree.nodes
	rootIndex := tree.root
	rootBox := nodes[rootIndex].aabb

	areaBase := f64Perimeter(rootBox)
	directCost := f64Perimeter(f64Union(rootBox, boxD))
	inheritedCost := 0.0

	bestSibling := rootIndex
	bestCost := directCost

	index := rootIndex
	for nodes[index].height > 0 {
		child1 := int(nodes[index].child1)
		child2 := int(nodes[index].child2)

		cost := directCost + inheritedCost
		if cost < bestCost {
			bestSibling = index
			bestCost = cost
		}

		inheritedCost += directCost - areaBase

		leaf1 := nodes[child1].height == 0
		leaf2 := nodes[child2].height == 0

		lowerCost1 := math.MaxFloat64
		box1 := nodes[child1].aabb
		directCost1 := f64Perimeter(f64Union(box1, boxD))
		area1 := 0.0
		if leaf1 {
			cost1 := directCost1 + inheritedCost
			if cost1 < bestCost {
				bestSibling = child1
				bestCost = cost1
			}
		} else {
			area1 = f64Perimeter(box1)
			lowerCost1 = inheritedCost + directCost1 + math.Min(areaD-area1, 0)
		}

		lowerCost2 := math.MaxFloat64
		box2 := nodes[child2].aabb
		directCost2 := f64Perimeter(f64Union(box2, boxD))
		area2 := 0.0
		if leaf2 {
			cost2 := directCost2 + inheritedCost
			if cost2 < bestCost {
				bestSibling = child2
				bestCost = cost2
			}
		} else {
			area2 = f64Perimeter(box2)
			lowerCost2 = inheritedCost + directCost2 + math.Min(areaD-area2, 0)
		}

		if leaf1 && leaf2 {
			break
		}
		if bestCost <= lowerCost1 && bestCost <= lowerCost2 {
			break
		}

		if lowerCost1 == lowerCost2 && !leaf1 {
			c1x, c1y := f64Center(box1)
			c2x, c2y := f64Center(box2)
			d1x, d1y := c1x-centerDX, c1y-centerDY
			d2x, d2y := c2x-centerDX, c2y-centerDY
			lowerCost1 = d1x*d1x + d1y*d1y
			lowerCost2 = d2x*d2x + d2y*d2y
		}

		if lowerCost1 < lowerCost2 && !leaf1 {
			index = child1
			areaBase = area1
			directCost = directCost1
		} else {
			index = child2
			areaBase = area2
			directCost = directCost2
		}
	}
	return bestSibling
}

// rotateNodes mirrors rotateNodes: the same four swaps by perimeter.
func (tree *f64Tree) rotateNodes(iA int) {
	nodes := tree.nodes
	A := &nodes[iA]
	if A.height < 2 {
		return
	}
	iB, iC := int(A.child1), int(A.child2)
	B, C := &nodes[iB], &nodes[iC]

	swapBF := func(iF int, F, G *f64TreeNode, aabbBG f64AABB) {
		A.child1 = int32(iF)
		C.child1 = int32(iB)
		B.parent = int32(iC)
		F.parent = int32(iA)
		C.aabb = aabbBG
		C.height = 1 + max(B.height, G.height)
		A.height = 1 + max(C.height, F.height)
	}
	swapBG := func(iG int, F, G *f64TreeNode, aabbBF f64AABB) {
		A.child1 = int32(iG)
		C.child2 = int32(iB)
		B.parent = int32(iC)
		G.parent = int32(iA)
		C.aabb = aabbBF
		C.height = 1 + max(B.height, F.height)
		A.height = 1 + max(C.height, G.height)
	}
	swapCD := func(iD int, D, E *f64TreeNode, aabbCE f64AABB) {
		A.child2 = int32(iD)
		B.child1 = int32(iC)
		C.parent = int32(iB)
		D.parent = int32(iA)
		B.aabb = aabbCE
		B.height = 1 + max(C.height, E.height)
		A.height = 1 + max(B.height, D.height)
	}
	swapCE := func(iE int, D, E *f64TreeNode, aabbCD f64AABB) {
		A.child2 = int32(iE)
		B.child2 = int32(iC)
		C.parent = int32(iB)
		E.parent = int32(iA)
		B.aabb = aabbCD
		B.height = 1 + max(C.height, D.height)
		A.height = 1 + max(B.height, E.height)
	}

	switch {
	case B.height == 0:
		iF, iG := int(C.child1), int(C.child2)
		F, G := &nodes[iF], &nodes[iG]
		costBase := f64Perimeter(C.aabb)
		aabbBG := f64Union(B.aabb, G.aabb)
		costBF := f64Perimeter(aabbBG)
		aabbBF := f64Union(B.aabb, F.aabb)
		costBG := f64Perimeter(aabbBF)
		if costBase < costBF && costBase < costBG {
			return
		}
		if costBF < costBG {
			swapBF(iF, F, G, aabbBG)
		} else {
			swapBG(iG, F, G, aabbBF)
		}
	case C.height == 0:
		iD, iE := int(B.child1), int(B.child2)
		D, E := &nodes[iD], &nodes[iE]
		costBase := f64Perimeter(B.aabb)
		aabbCE := f64Union(C.aabb, E.aabb)
		costCD := f64Perimeter(aabbCE)
		aabbCD := f64Union(C.aabb, D.aabb)
		costCE := f64Perimeter(aabbCD)
		if costBase < costCD && costBase < costCE {
			return
		}
		if costCD < costCE {
			swapCD(iD, D, E, aabbCE)
		} else {
			swapCE(iE, D, E, aabbCD)
		}
	default:
		iD, iE := int(B.child1), int(B.child2)
		iF, iG := int(C.child1), int(C.child2)
		D, E := &nodes[iD], &nodes[iE]
		F, G := &nodes[iF], &nodes[iG]

		areaB := f64Perimeter(B.aabb)
		areaC := f64Perimeter(C.aabb)
		costBase := areaB + areaC
		bestRotation := rotateNone
		bestCost := costBase

		aabbBG := f64Union(B.aabb, G.aabb)
		if costBF := areaB + f64Perimeter(aabbBG); costBF < bestCost {
			bestRotation, bestCost = rotateBF, costBF
		}
		aabbBF := f64Union(B.aabb, F.aabb)
		if costBG := areaB + f64Perimeter(aabbBF); costBG < bestCost {
			bestRotation, bestCost = rotateBG, costBG
		}
		aabbCE := f64Union(C.aabb, E.aabb)
		if costCD := areaC + f64Perimeter(aabbCE); costCD < bestCost {
			bestRotation, bestCost = rotateCD, costCD
		}
		aabbCD := f64Union(C.aabb, D.aabb)
		if costCE := areaC + f64Perimeter(aabbCD); costCE < bestCost {
			bestRotation = rotateCE
		}

		switch bestRotation {
		case rotateBF:
			swapBF(iF, F, G, aabbBG)
		case rotateBG:
			swapBG(iG, F, G, aabbBF)
		case rotateCD:
			swapCD(iD, D, E, aabbCE)
		case rotateCE:
			swapCE(iE, D, E, aabbCD)
		}
	}
}

// insertLeaf mirrors insertLeaf with the rotations on.
func (tree *f64Tree) insertLeaf(leaf int) {
	if tree.root == nullIndex {
		tree.root = leaf
		tree.nodes[leaf].parent = nullIndex
		return
	}

	leafAABB := tree.nodes[leaf].aabb
	sibling := tree.findBestSibling(leafAABB)

	oldParent := int(tree.nodes[sibling].parent)
	newParent := tree.allocate()

	nodes := tree.nodes
	nodes[newParent].parent = int32(oldParent)
	nodes[newParent].userData = ^uint64(0)
	nodes[newParent].aabb = f64Union(leafAABB, nodes[sibling].aabb)
	nodes[newParent].height = nodes[sibling].height + 1

	if oldParent != nullIndex {
		if int(nodes[oldParent].child1) == sibling {
			nodes[oldParent].child1 = int32(newParent)
		} else {
			nodes[oldParent].child2 = int32(newParent)
		}
	} else {
		tree.root = newParent
	}
	nodes[newParent].child1 = int32(sibling)
	nodes[newParent].child2 = int32(leaf)
	nodes[sibling].parent = int32(newParent)
	nodes[leaf].parent = int32(newParent)

	index := int(nodes[leaf].parent)
	for index != nullIndex {
		child1 := int(nodes[index].child1)
		child2 := int(nodes[index].child2)
		nodes[index].aabb = f64Union(nodes[child1].aabb, nodes[child2].aabb)
		nodes[index].height = 1 + max(nodes[child1].height, nodes[child2].height)
		tree.rotateNodes(index)
		index = int(nodes[index].parent)
	}
}

// createProxy mirrors createProxy.
func (tree *f64Tree) createProxy(aabb f64AABB, userData uint64) int {
	proxyId := tree.allocate()
	node := &tree.nodes[proxyId]
	node.aabb = aabb
	node.userData = userData
	node.height = 0
	tree.insertLeaf(proxyId)
	return proxyId
}

// query mirrors query with the same fixed stack. It returns the node
// visits.
func (tree *f64Tree) query(aabb f64AABB, callback func(proxyId int, userData uint64) bool) int {
	if tree.nodeCount == 0 {
		return 0
	}
	var stack [treeStackSize]int
	stackCount := 1
	stack[0] = tree.root
	visits := 0
	for stackCount > 0 {
		stackCount--
		nodeId := stack[stackCount]
		node := &tree.nodes[nodeId]
		visits++
		if f64Overlaps(node.aabb, aabb) {
			if node.height == 0 {
				if !callback(nodeId, node.userData) {
					return visits
				}
			} else {
				stack[stackCount] = int(node.child1)
				stack[stackCount+1] = int(node.child2)
				stackCount += 2
			}
		}
	}
	return visits
}

// The tree query scene: one hundred unit boxes on a ten by ten grid with
// a half unit gap, and a query box over four boxes. The bounds are
// in half units so both formats build the same boxes.
const treeBenchSide = 10

func treeBenchBox(i int) [4]int {
	x := 3 * (i % treeBenchSide)
	y := 3 * (i / treeBenchSide)
	return [4]int{x, y, x + 2, y + 2}
}

var treeBenchQuery = [4]int{12, 12, 17, 17}

func halfUnitsQ(box [4]int) AABB {
	half := QHalf()
	return AABB{
		LowerBound: Vec2{X: QFromInt(box[0]).Mul(half), Y: QFromInt(box[1]).Mul(half)},
		UpperBound: Vec2{X: QFromInt(box[2]).Mul(half), Y: QFromInt(box[3]).Mul(half)},
	}
}

func halfUnitsF64(box [4]int) f64AABB {
	return f64AABB{0.5 * float64(box[0]), 0.5 * float64(box[1]), 0.5 * float64(box[2]), 0.5 * float64(box[3])}
}

func BenchmarkTreeQueryQ(b *testing.B) {
	tree := createTree(16)
	for i := range treeBenchSide * treeBenchSide {
		tree.createProxy(halfUnitsQ(treeBenchBox(i)), DefaultCategoryBits, uint64(i))
	}
	query := halfUnitsQ(treeBenchQuery)

	hits := 0
	callback := func(int, uint64) bool {
		hits++
		return true
	}
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		tree.overlapAABB(query, DefaultMaskBits, callback)
	}
	b.StopTimer()
	if hits != 4*b.N {
		b.Fatalf("the query hit %d boxes over %d runs, want 4 each", hits, b.N)
	}
	destroyTree(&tree)
}

func BenchmarkTreeQueryF64(b *testing.B) {
	tree := newF64Tree()
	for i := range treeBenchSide * treeBenchSide {
		tree.createProxy(halfUnitsF64(treeBenchBox(i)), uint64(i))
	}
	query := halfUnitsF64(treeBenchQuery)

	hits := 0
	callback := func(int, uint64) bool {
		hits++
		return true
	}
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		tree.query(query, callback)
	}
	b.StopTimer()
	if hits != 4*b.N {
		b.Fatalf("the query hit %d boxes over %d runs, want 4 each", hits, b.N)
	}
}

// The pair update composite moves every proxy of the pyramid and runs the
// pair search with every pair already known, so the timer sees the tree
// walks and the pair rules without contact creation.

func BenchmarkUpdateBroadPhasePairsQ(b *testing.B) {
	def := DefaultWorldDef()
	def.EnableSleep = false
	worldId := CreateWorld(&def)
	defer DestroyWorld(worldId)
	buildPyramid(worldId, pyramidRows)
	w := getWorldFromId(worldId)
	updateBroadPhasePairs(w, &w.solverContext)
	w.treeTask.wait()
	contacts := w.contactIdPool.IdCount()
	// Step grows the arena after the first pass; the bench does the same.
	w.arena.Grow()

	moveAll := func() {
		for i := range w.shapes {
			if w.shapes[i].proxyKey != nullIndex {
				w.broadPhase.markProxyMovedSerial(w.shapes[i].proxyKey)
			}
		}
	}
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		moveAll()
		updateBroadPhasePairs(w, &w.solverContext)
		w.treeTask.wait()
	}
	b.StopTimer()
	if w.contactIdPool.IdCount() != contacts {
		b.Fatal("the pair update created contacts in the steady state")
	}
}

// f64BroadPhase mirrors the three trees, the move buffer and the pair
// rules of the broadphase. The sets are the same integer hash sets.
type f64BroadPhase struct {
	trees     [BodyTypeCount]*f64Tree
	bodies    []int
	keys      []int
	moveArray []int
	moveSet   container.HashSet
	pairSet   container.HashSet
	pairs     int
	onPair    func(shapeA, shapeB int)
}

// moveAll buffers every proxy.
func (bp *f64BroadPhase) moveAll() {
	for _, key := range bp.keys {
		bp.bufferMove(key)
	}
}

func (bp *f64BroadPhase) bufferMove(proxyKey int) {
	if !bp.moveSet.AddKey(uint64(proxyKey + 1)) {
		bp.moveArray = append(bp.moveArray, proxyKey)
	}
}

// findPairs mirrors findPairs and pairQueryCallback: the self test, the
// move set rule, the pair set and the body test.
func (bp *f64BroadPhase) findPairs() {
	for _, queryProxyKey := range bp.moveArray {
		queryProxyType := proxyTypeOf(queryProxyKey)
		proxyId := proxyIdOf(queryProxyKey)
		fatAABB := bp.trees[queryProxyType].nodes[proxyId].aabb
		queryShapeIndex := int(bp.trees[queryProxyType].nodes[proxyId].userData)

		var treeType BodyType
		callback := func(proxyId int, userData uint64) bool {
			shapeId := int(userData)
			proxyKey := proxyKeyOf(proxyId, treeType)
			if proxyKey == queryProxyKey {
				return true
			}
			if queryProxyType == DynamicBody {
				if treeType == DynamicBody && proxyKey < queryProxyKey && bp.moveSet.ContainsKey(uint64(proxyKey+1)) {
					return true
				}
			} else if bp.moveSet.ContainsKey(uint64(proxyKey + 1)) {
				return true
			}
			pairKey := container.ShapePairKey(shapeId, queryShapeIndex)
			if bp.pairSet.ContainsKey(pairKey) {
				return true
			}
			if bp.bodies[shapeId] == bp.bodies[queryShapeIndex] {
				return true
			}
			bp.pairSet.AddKey(pairKey)
			bp.pairs++
			if bp.onPair != nil {
				bp.onPair(min(shapeId, queryShapeIndex), max(shapeId, queryShapeIndex))
			}
			return true
		}

		if queryProxyType == DynamicBody {
			treeType = KinematicBody
			bp.trees[KinematicBody].query(fatAABB, callback)
			treeType = StaticBody
			bp.trees[StaticBody].query(fatAABB, callback)
		}
		treeType = DynamicBody
		bp.trees[DynamicBody].query(fatAABB, callback)
	}
	bp.moveArray = bp.moveArray[:0]
	container.ClearSet(&bp.moveSet)
}

// newF64PyramidBroadPhase fills the trees with the fat bounds of the
// pyramid. The ground is shape 0 on body 0; box i is shape i+1 on body i+1.
func newF64PyramidBroadPhase() *f64BroadPhase {
	bp := &f64BroadPhase{moveSet: container.CreateSet(16), pairSet: container.CreateSet(16)}
	for i := range bp.trees {
		bp.trees[i] = newF64Tree()
	}
	// The fat bounds grow by the speculative distance and the margin.
	grow := QToFloat64(speculativeDistance) + QToFloat64(maxAABBMargin)

	rows := float64(pyramidRows)
	ground := f64AABB{-rows - grow, -1 - grow, rows + grow, grow}
	bp.bodies = append(bp.bodies, 0)
	bp.keys = append(bp.keys, proxyKeyOf(bp.trees[StaticBody].createProxy(ground, 0), StaticBody))
	for i, c := range pyramidCenters(pyramidRows) {
		x, y := 0.5*float64(c[0]), 0.5*float64(c[1])
		fat := f64AABB{x - 0.5 - grow, y - 0.5 - grow, x + 0.5 + grow, y + 0.5 + grow}
		bp.bodies = append(bp.bodies, i+1)
		bp.keys = append(bp.keys, proxyKeyOf(bp.trees[DynamicBody].createProxy(fat, uint64(i+1)), DynamicBody))
	}
	return bp
}

func BenchmarkUpdateBroadPhasePairsF64(b *testing.B) {
	bp := newF64PyramidBroadPhase()
	bp.moveAll()
	bp.findPairs()
	pairs := bp.pairs

	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		bp.moveAll()
		bp.findPairs()
	}
	b.StopTimer()
	if bp.pairs != pairs {
		b.Fatal("the pair search created pairs in the steady state")
	}
	container.DestroySet(&bp.moveSet)
	container.DestroySet(&bp.pairSet)
}

// The distance and the time of impact pairs measure the iterative
// narrowphase on two rotated unit boxes. The mirrors live in
// distance_internal_test.go.

func benchDistanceInput() DistanceInput {
	box := MakeSquare(QOne())
	proxy := MakeProxy(box.Vertices[:box.Count], QZero())
	return DistanceInput{
		ProxyA:    proxy,
		ProxyB:    proxy,
		Transform: Transform{P: Vec2{X: QFromInt(3), Y: QHalf()}, Q: MakeRot(QFromRatio(1, 8))},
		UseRadii:  true,
	}
}

// BenchmarkShapeDistanceQ runs the GJK solver from a cold cache.
func BenchmarkShapeDistanceQ(b *testing.B) {
	input := benchDistanceInput()

	var result DistanceOutput
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		var cache SimplexCache
		result = ComputeShapeDistance(&input, &cache, nil)
	}
	runtime.KeepAlive(result)
	if !QHalf().Less(result.Distance) {
		b.Fatal("the boxes are not apart")
	}
}

// BenchmarkShapeDistanceF64 runs the float64 mirror over the same boxes.
func BenchmarkShapeDistanceF64(b *testing.B) {
	input := benchDistanceInput()
	pa, pb := proxyToF64(&input.ProxyA), proxyToF64(&input.ProxyB)
	xfA, xfB := transformToF64(TransformIdentity()), transformToF64(input.Transform)

	var result f64DistanceOutput
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		var cache f64SimplexCache
		result = shapeDistanceF64(&pa, &pb, xfA, xfB, true, &cache)
	}
	runtime.KeepAlive(result)
	if result.distance <= 0.5 {
		b.Fatal("the boxes are not apart")
	}
}

func benchTOIInput() TOIInput {
	input := benchDistanceInput()
	return TOIInput{
		ProxyA: input.ProxyA,
		ProxyB: input.ProxyB,
		SweepA: Sweep{Q1: RotIdentity(), Q2: RotIdentity()},
		SweepB: Sweep{
			C1: Vec2{X: QFromInt(5), Y: QHalf()},
			C2: Vec2{X: QFromInt(-5), Y: QHalf()},
			Q1: MakeRot(QFromRatio(1, 8)),
			Q2: MakeRot(QFromRatio(3, 8)),
		},
		MaxFraction: QOne(),
	}
}

// BenchmarkTimeOfImpactQ runs one sweep that turns and hits.
func BenchmarkTimeOfImpactQ(b *testing.B) {
	input := benchTOIInput()

	var result TOIOutput
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		result = ComputeTimeOfImpact(&input)
	}
	runtime.KeepAlive(result)
	if result.State != TOIStateHit {
		b.Fatal("the sweep did not hit")
	}
}

// BenchmarkTimeOfImpactF64 runs the float64 mirror over the same sweep.
func BenchmarkTimeOfImpactF64(b *testing.B) {
	input := benchTOIInput()
	pa, pb := proxyToF64(&input.ProxyA), proxyToF64(&input.ProxyB)
	sa, sb := sweepToF64(&input.SweepA), sweepToF64(&input.SweepB)

	var result f64TOIOutput
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		result = timeOfImpactF64(&pa, &pb, sa, sb, 1)
	}
	runtime.KeepAlive(result)
	if result.state != TOIStateHit {
		b.Fatal("the sweep did not hit")
	}
}

// The bullet composite keeps fast bodies fast: small boxes bounce between
// two static walls at two hundred metres per second, so every step runs
// the continuous stage for every one of them. Half are bullets and sweep
// all three trees; the other half sweep the static tree only.

const bulletLaneCount = 64

func buildBulletRange(worldId WorldId, laneCount int) {
	wallDef := DefaultBodyDef()
	wallShape := DefaultShapeDef()
	wall := MakeBox(QHalf(), QFromInt(laneCount))
	for _, x := range [2]int{-30, 30} {
		wallDef.Position = ToPos(Vec2{X: QFromInt(x)})
		CreatePolygonShape(CreateBody(worldId, &wallDef), &wallShape, &wall)
	}

	boxDef := DefaultBodyDef()
	boxDef.Type = DynamicBody
	boxDef.LinearVelocity = Vec2{X: QFromInt(200)}
	boxDef.EnableSleep = false
	boxShape := DefaultShapeDef()
	boxShape.Material.Restitution = QOne()
	boxShape.Material.Friction = QZero()
	box := MakeSquare(QFromRatio(1, 10))
	for i := range laneCount {
		boxDef.Position = ToPos(Vec2{Y: QFromInt(i - laneCount/2)})
		boxDef.IsBullet = i%2 == 0
		CreatePolygonShape(CreateBody(worldId, &boxDef), &boxShape, &box)
	}
}

func BenchmarkStepBullets(b *testing.B) {
	stepInParallel(b)
	def := DefaultWorldDef()
	def.WorkerCount = *workersFlag
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	defer DestroyWorld(worldId)
	buildBulletRange(worldId, bulletLaneCount)
	w := getWorldFromId(worldId)

	dt := QOne().Div(QFromInt(60))

	// Warm up through several bounces so every buffer has grown.
	for range 120 {
		worldId.Step(dt, 4)
	}

	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		worldId.Step(dt, 4)
	}
	b.StopTimer()

	fast := 0
	for i := range w.solverSets[awakeSet].bodySims {
		if w.solverSets[awakeSet].bodySims[i].flags&bodyIsFast != 0 {
			fast++
		}
	}
	// A corner hit now and then bleeds speed, so a long run may slow a
	// few boxes; the stage must still run for most of them.
	if fast < 3*bulletLaneCount/4 {
		b.Fatalf("%d fast bodies, want at least %d", fast, 3*bulletLaneCount/4)
	}
}

// BenchmarkStepRevoluteChain measures the joint stages inside the whole
// pipeline: a chain of 32 unit boxes hangs from a static body by revolute
// joints and swings under gravity. Step must not allocate.
func BenchmarkStepRevoluteChain(b *testing.B) {
	stepInParallel(b)
	def := DefaultWorldDef()
	def.WorkerCount = *workersFlag
	worldId := CreateWorld(&def)
	defer DestroyWorld(worldId)
	buildRevoluteChain(worldId)

	dt := QOne().Div(QFromInt(60))

	// Warm up through later self-contacts so contact buffers reach capacity.
	for range 20000 {
		worldId.Step(dt, 4)
	}

	var before, after runtime.MemStats
	runtime.ReadMemStats(&before)
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		worldId.Step(dt, 4)
	}
	b.StopTimer()
	runtime.ReadMemStats(&after)
	// A worker that parks may take one runtime sudog when it wakes; the
	// strict count holds for the caller path only.
	if *workersFlag == 1 && after.Mallocs != before.Mallocs {
		b.Fatalf("Step allocated %d times (%d bytes) after warmup", after.Mallocs-before.Mallocs, after.TotalAlloc-before.TotalAlloc)
	}
}

func buildRevoluteChain(worldId WorldId) {
	groundDef := DefaultBodyDef()
	prevId := CreateBody(worldId, &groundDef)

	boxDef := DefaultBodyDef()
	boxDef.Type = DynamicBody
	boxDef.EnableSleep = false
	shapeDef := DefaultShapeDef()
	box := MakeBox(QHalf(), QHalf())
	jointDef := DefaultRevoluteJointDef()
	jointDef.Base.LocalFrameA.P = Vec2{X: QHalf()}
	jointDef.Base.LocalFrameB.P = Vec2{X: QHalf().Neg()}
	for i := range 32 {
		boxDef.Position = ToPos(Vec2{X: QFromInt(i + 1)})
		bodyId := CreateBody(worldId, &boxDef)
		CreatePolygonShape(bodyId, &shapeDef, &box)
		jointDef.Base.BodyIdA = prevId
		jointDef.Base.BodyIdB = bodyId
		CreateRevoluteJoint(worldId, &jointDef)
		prevId = bodyId
	}
}

// BenchmarkSolveRevoluteJointQ runs one biased solve of the revolute mirror
// case. The states reset before each iteration so the impulses stay
// bounded.
func BenchmarkSolveRevoluteJointQ(b *testing.B) {
	c := makeRevoluteMirrorCase(b)
	stateA, stateB := *c.stateA, *c.stateB
	b.ResetTimer()
	for range b.N {
		*c.stateA, *c.stateB = stateA, stateB
		solveRevoluteJoint(c.js, c.context, true)
	}
}

// BenchmarkSolveRevoluteJointF64 runs the float64 mirror over the same
// case.
func BenchmarkSolveRevoluteJointF64(b *testing.B) {
	c := makeRevoluteMirrorCase(b)
	h, invH := qToF64(c.context.h), qToF64(c.context.invH)
	b.ResetTimer()
	for range b.N {
		fA, fB := c.fA, c.fB
		f64SolveRevoluteJoint(c.mirror, &fA, &fB, h, invH, true)
	}
}

// BenchmarkSolvePlanes measures one call of the mover's plane solver against
// four rigid planes boxing in the target translation.
func BenchmarkSolvePlanes(b *testing.B) {
	planes := []CollisionPlane{
		{Plane: Plane{Normal: Vec2{Y: QOne()}, Offset: QFromInt(-5)}, PushLimit: Huge},
		{Plane: Plane{Normal: Vec2{X: QOne()}, Offset: QFromInt(-5)}, PushLimit: Huge},
		{Plane: Plane{Normal: Vec2{X: QOne().Neg()}, Offset: QFromInt(-5)}, PushLimit: Huge},
		{Plane: Plane{Normal: Vec2{Y: QOne().Neg()}, Offset: QFromInt(-5)}, PushLimit: Huge},
	}
	target := Vec2{X: QFromInt(1), Y: QFromInt(-8)}

	var result PlaneSolverResult
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		result = SolvePlanes(target, planes)
	}
	runtime.KeepAlive(result)
}
