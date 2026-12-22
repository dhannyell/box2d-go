package b2

import "testing"

// This file tests the Step pipeline: exact integration, sleep tracking, the
// zero-allocation contract and bit-for-bit reproducibility.

// stepDt returns the recommended fixed time step of 1/60 second.
func stepDt() Q {
	return QOne().Div(QFromInt(60))
}

// addDynamicBox creates a dynamic body with a unit box at the position.
func addDynamicBox(t *testing.T, worldId WorldId, position Vec2) BodyId {
	t.Helper()
	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = ToPos(position)
	bodyId := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QOne())
	CreatePolygonShape(bodyId, &shapeDef, &box)
	return bodyId
}

func requirePanic(t *testing.T, f func()) {
	t.Helper()
	defer func() {
		if recover() == nil {
			t.Errorf("call did not panic")
		}
	}()
	f()
}

// TestStepAppliesGravityExactly pins the integration order: with no damping
// and no rotation, the velocity is the exact sum of the sub-step impulses
// and the position is the exact sum of the sub-step displacements.
func TestStepAppliesGravityExactly(t *testing.T) {
	worldId := createTestWorld(t)
	bodyId := addDynamicBox(t, worldId, v2(0, 10))

	dt := stepDt()
	const subStepCount = 4
	const stepCount = 8

	h := dt.Div(QFromInt(subStepCount))
	gravity := worldId.GetGravity()

	// The scalar mirror of the loop: velocity gains h*g per sub-step and the
	// position gains h*v after each velocity update.
	wantVelocityY := QZero()
	wantPositionY := posY(bodyId.GetPosition())
	for range stepCount {
		deltaY := QZero()
		for range subStepCount {
			wantVelocityY = wantVelocityY.Add(h.Mul(gravity.Y))
			deltaY = deltaY.Add(h.Mul(wantVelocityY))
		}
		wantPositionY = wantPositionY.Add(deltaY)
	}

	for range stepCount {
		worldId.Step(dt, subStepCount)
	}

	w := getWorldFromId(worldId)
	b := getBodyFullId(w, bodyId)
	state := getBodyState(w, b)
	if !state.linearVelocity.Y.Eq(wantVelocityY) {
		t.Errorf("velocity y = %v, want %v", state.linearVelocity.Y, wantVelocityY)
	}
	if !posY(bodyId.GetPosition()).Eq(wantPositionY) {
		t.Errorf("position y = %v, want %v", bodyId.GetPosition().Y, wantPositionY)
	}
	if !posX(bodyId.GetPosition()).Eq(QZero()) {
		t.Errorf("position x moved to %v", bodyId.GetPosition().X)
	}
}

// TestStepAppliesDampingByTheReciprocal covers the Pade damping factor: fixed
// mode divides by the denominator and float mode multiplies by its reciprocal.
func TestStepAppliesDampingByTheReciprocal(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.LinearVelocity = Vec2{X: QFromInt(12), Y: QFromInt(-7)}
	bodyDef.AngularVelocity = QMustParse("0.25")
	bodyDef.LinearDamping = QMustParse("0.4")
	bodyDef.AngularDamping = QMustParse("0.7")
	bodyId := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QOne())
	CreatePolygonShape(bodyId, &shapeDef, &box)

	w := getWorldFromId(worldId)
	b := getBodyFullId(w, bodyId)
	initialState := *getBodyState(w, b)
	dt := stepDt()
	worldId.Step(dt, 1)

	state := getBodyState(w, b)
	linearDamping := makeRecip(QOne().Add(dt.Mul(bodyDef.LinearDamping)))
	angularDamping := makeRecip(QOne().Add(dt.Mul(bodyDef.AngularDamping)))
	wantLinear := Vec2{
		X: linearDamping.scale(initialState.linearVelocity.X),
		Y: linearDamping.scale(initialState.linearVelocity.Y),
	}
	wantAngular := angularDamping.scale(initialState.angularVelocity)
	if state.linearVelocity != wantLinear {
		t.Errorf("linear velocity = %v, want %v", state.linearVelocity, wantLinear)
	}
	if !state.angularVelocity.Eq(wantAngular) {
		t.Errorf("angular velocity = %v, want %v", state.angularVelocity, wantAngular)
	}
}

// TestStepAppliesTorqueAndArcSpeedInRadians pins the unit of the state: the
// torque delta and the arc speed of the sleep test use radians per second.
func TestStepAppliesTorqueAndArcSpeedInRadians(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.AngularVelocity = QMustParse("0.02")
	bodyDef.SleepThreshold = QMustParse("0.1")
	bodyId := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QOne())
	CreatePolygonShape(bodyId, &shapeDef, &box)

	w := getWorldFromId(worldId)
	b := getBodyFullId(w, bodyId)
	sim := getBodySim(w, b)
	sim.torque = tau
	b.sleepTime = QOne()

	dt := stepDt()
	wantAngular := bodyDef.AngularVelocity.Mul(tau).Add(dt.Mul(sim.invInertia).Mul(sim.torque))
	worldId.Step(dt, 1)

	state := getBodyState(w, b)
	if !state.angularVelocity.Eq(wantAngular) {
		t.Errorf("angular velocity = %v, want %v", state.angularVelocity, wantAngular)
	}
	if !b.sleepTime.Eq(QZero()) {
		t.Errorf("sleep time = %v, want zero for the rotating body", b.sleepTime)
	}
}

// TestStepRefreshesFastBodyBoundsWithoutAHit pins the no-hit path of the
// continuous stage: the shape keeps the tight bounds of the end transform,
// as the reference does, the fat bounds still contain them, and the
// previous transform advances.
func TestStepRefreshesFastBodyBoundsWithoutAHit(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.LinearVelocity = Vec2{X: QFromInt(100)}
	bodyId := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QOne())
	shapeId := CreatePolygonShape(bodyId, &shapeDef, &box)

	w := getWorldFromId(worldId)
	s := getShape(w, shapeId)
	before := s.aabb
	worldId.Step(stepDt(), 4)

	b := getBodyFullId(w, bodyId)
	sim := getBodySim(w, b)
	if sim.flags&bodyIsFast == 0 {
		t.Fatal("the body is not marked fast")
	}
	if want := computeShapeAABB(s, sim.transform); s.aabb != want {
		t.Errorf("shape AABB = %+v, want %+v", s.aabb, want)
	}
	if s.aabb == before {
		t.Errorf("shape AABB did not move with the fast body")
	}
	if !AABBContains(w.fatAABBs[s.id], s.aabb) {
		t.Errorf("fat AABB %+v does not contain %+v", w.fatAABBs[s.id], s.aabb)
	}
	if sim.center0 != sim.center || sim.rotation0 != sim.transform.Q {
		t.Errorf("previous transform was not advanced")
	}
}

// TestStepRejectsInvalidInput covers the public assertions retained as
// panics in every build.
func TestStepRejectsInvalidInput(t *testing.T) {
	worldId := createTestWorld(t)

	t.Run("non-positive sub-step count", func(t *testing.T) {
		requirePanic(t, func() { worldId.Step(stepDt(), 0) })
	})
	t.Run("locked world", func(t *testing.T) {
		w := getWorldFromId(worldId)
		w.locked = true
		defer func() { w.locked = false }()
		requirePanic(t, func() { worldId.Step(stepDt(), 4) })
	})
}

// TestStepTracksSleepTime pins the finalize branch: a body at rest
// accumulates sleep time, a moving body resets it.
func TestStepTracksSleepTime(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })

	restingId := addDynamicBox(t, worldId, v2(0, 0))

	movingId := addDynamicBox(t, worldId, v2(10, 0))

	dt := stepDt()
	const stepCount = 10
	for range stepCount {
		worldId.Step(dt, 4)
	}

	w := getWorldFromId(worldId)
	resting := getBodyFullId(w, restingId)
	wantSleep := dt.Mul(QFromInt(stepCount))
	if !resting.sleepTime.Eq(wantSleep) {
		t.Errorf("sleep time at rest = %v, want %v", resting.sleepTime, wantSleep)
	}

	// A push above the sleep threshold resets the sleep time.
	moving := getBodyFullId(w, movingId)
	getBodyState(w, moving).linearVelocity = Vec2{X: QOne()}
	worldId.Step(dt, 4)
	if !moving.sleepTime.Eq(QZero()) {
		t.Errorf("sleep time in motion = %v, want zero", moving.sleepTime)
	}
}

// TestStepAllocatesNothing pins the hot-path contract: after the first
// step that activates a contact, a step allocates nothing. The first step
// grows the graph colors, the arena and the event buffers once, as the
// reference does. Sleep stays off so the contact and the joint keep
// solving.
func TestStepAllocatesNothing(t *testing.T) {
	def := DefaultWorldDef()
	def.EnableSleep = false
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })
	boxOnGround(t, worldId, QZero())
	var boxIds [8]BodyId
	for i := range 8 {
		boxIds[i] = addDynamicBox(t, worldId, v2(10+i*3, 0))
	}
	jointDef := DefaultRevoluteJointDef()
	jointDef.Base.BodyIdA, jointDef.Base.BodyIdB = boxIds[0], boxIds[1]
	jointDef.Base.LocalFrameA.P = Vec2{X: QFromInt(2)}
	jointDef.Base.LocalFrameB.P = Vec2{X: QFromInt(-1)}
	CreateRevoluteJoint(worldId, &jointDef)
	w := getWorldFromId(worldId)

	dt := stepDt()
	worldId.Step(dt, 4)
	if len(w.constraintGraph.colors[overflowIndex-1].contactSims) != 1 {
		t.Fatalf("the warm-up step did not activate the contact")
	}

	allocs := testing.AllocsPerRun(10, func() {
		worldId.Step(dt, 4)
	})
	if allocs != 0 {
		t.Errorf("Step allocates %v times per call, want 0", allocs)
	}
}

// TestStepIsReproducibleBitForBit pins determinism: two identical builds
// produce the same checksum at every step.
func TestStepIsReproducibleBitForBit(t *testing.T) {
	build := func() WorldId {
		worldId := createTestWorld(t)
		for i := range 5 {
			id := addDynamicBox(t, worldId, v2(i*3, i))
			w := getWorldFromId(worldId)
			b := getBodyFullId(w, id)
			getBodyState(w, b).angularVelocity = QMustParse("0.1")
		}
		return worldId
	}

	world1 := build()
	world2 := build()

	dt := stepDt()
	for step := range 120 {
		world1.Step(dt, 4)
		world2.Step(dt, 4)
		c1, c2 := Checksum(world1), Checksum(world2)
		if c1 != c2 {
			t.Fatalf("checksums diverge at step %d: %d and %d", step, c1, c2)
		}
	}
}

// TestStepIgnoresStaleBodySimHints destroys and creates bodies so that the
// hints of resting contacts point at other bodies, and compares with a world
// that starts every step without hints.
func TestStepIgnoresStaleBodySimHints(t *testing.T) {
	var worlds [2]WorldId
	var bodies [2][]BodyId
	for k := range worlds {
		worlds[k] = createTestWorld(t)
		for i := range 6 {
			addStaticCircle(t, worlds[k], v2(i*3, 0))
			bodies[k] = append(bodies[k], addDynamicBox(t, worlds[k], v2(i*3, 1)))
		}
	}

	dt := stepDt()
	for step := range 60 {
		if step == 20 {
			for k := range worlds {
				DestroyBody(bodies[k][1])
				addDynamicBox(t, worlds[k], v2(3, 4))
			}
		}
		w := getWorldFromId(worlds[1])
		clearHints := func(sims []contactSim) {
			for i := range sims {
				sims[i].hintA, sims[i].hintB = bodySimHint{}, bodySimHint{}
			}
		}
		clearHints(w.solverSets[awakeSet].contactSims)
		for i := range w.constraintGraph.colors {
			clearHints(w.constraintGraph.colors[i].contactSims)
		}

		worlds[0].Step(dt, 4)
		worlds[1].Step(dt, 4)
		if c1, c2 := Checksum(worlds[0]), Checksum(worlds[1]); c1 != c2 {
			t.Fatalf("checksums diverge at step %d: %d and %d", step, c1, c2)
		}
	}
}

// TestStepPutsARestingIslandToSleep pins the sleep tail of solve: a body
// at rest for the sleep time leaves the awake set, and a moving body stays.
func TestStepPutsARestingIslandToSleep(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })

	restingId := addDynamicBox(t, worldId, v2(0, 0))
	movingId := addDynamicBox(t, worldId, v2(10, 0))
	w := getWorldFromId(worldId)
	moving := getBodyFullId(w, movingId)
	getBodyState(w, moving).linearVelocity = Vec2{X: QOne()}

	dt := stepDt()
	// The sleep time is one half second. A rounded 1/60 times 30 falls one
	// bit short, so the 31st step crosses it.
	for range 31 {
		worldId.Step(dt, 4)
	}

	resting := getBodyFullId(w, restingId)
	if resting.setIndex < firstSleepingSet {
		t.Fatalf("the resting body is in set %d, want a sleeping set", resting.setIndex)
	}
	if moving.setIndex != awakeSet {
		t.Errorf("the moving body is in set %d, want the awake set", moving.setIndex)
	}
	if len(w.solverSets[awakeSet].islandSims) != 1 {
		t.Errorf("the awake set holds %d islands, want 1", len(w.solverSets[awakeSet].islandSims))
	}
	validateSolverSets(w)
}

// TestStepSplitsTheIslandBeforeItSleeps pins the split candidate: an
// island with a removed constraint cannot sleep, so the finalize picks it
// for a split and the next step splits it into two sleeping islands.
func TestStepSplitsTheIslandBeforeItSleeps(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })

	idA := addDynamicBox(t, worldId, v2(0, 0))
	idB := addDynamicBox(t, worldId, v2(10, 0))
	w := getWorldFromId(worldId)

	// Join the islands, then remove the link so the split is pending.
	c := startTouching(t, w, idA, idB)
	c.flags &^= contactTouchingFlag
	destroyContact(w, c, false)

	bodyA := getBodyFullId(w, idA)
	if w.islands[bodyA.islandId].constraintRemoveCount != 1 {
		t.Fatalf("the island has no pending split")
	}

	dt := stepDt()
	const maxSleepSteps = 62
	splitStep := 0
	for step := 1; step <= maxSleepSteps; step++ {
		worldId.Step(dt, 4)
		if w.splitIslandId != nullIndex {
			splitStep = step
			break
		}
	}
	if splitStep == 0 {
		t.Fatalf("the finalize did not pick the split candidate within %d steps", maxSleepSteps)
	}
	t.Logf("split candidate selected on step %d", splitStep)
	if bodyA.setIndex != awakeSet {
		t.Fatalf("the island slept with a pending split")
	}

	worldId.Step(dt, 4)
	bodyB := getBodyFullId(w, idB)
	if bodyA.islandId == bodyB.islandId {
		t.Errorf("the bodies still share island %d", bodyA.islandId)
	}
	if bodyA.setIndex < firstSleepingSet || bodyB.setIndex < firstSleepingSet {
		t.Errorf("the split islands are in sets %d and %d, want sleeping sets", bodyA.setIndex, bodyB.setIndex)
	}
	if w.splitIslandId != nullIndex {
		t.Errorf("the split candidate is still set")
	}
	validateSolverSets(w)
}

// The tests below cover the collide block of Step: the touch state changes, the
// contact events and the move events. The pair update of the broadphase
// creates every contact.

// boxOnGround builds a static ground with its top at y = 0 and a unit box
// of mass one above it. The box sits at the height y, so a positive height
// starts a fall.
func boxOnGround(t *testing.T, worldId WorldId, height Q) BodyId {
	t.Helper()
	w := getWorldFromId(worldId)

	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: QHalf().Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	shapeDef.EnableContactEvents = true
	shapeDef.EnableHitEvents = true
	ground := MakeBox(QFromInt(5), QHalf())
	CreatePolygonShape(groundId, &shapeDef, &ground)

	boxDef := DefaultBodyDef()
	boxDef.Type = DynamicBody
	boxDef.Position = ToPos(Vec2{Y: QHalf().Add(height)})
	boxId := CreateBody(worldId, &boxDef)
	unit := MakeBox(QHalf(), QHalf())
	CreatePolygonShape(boxId, &shapeDef, &unit)

	_ = w
	return boxId
}

// TestStepLandsAFallingBox pins the whole pipeline: the collide pass
// starts the touch, the solver holds the box on the ground and the sleep
// tail puts it to sleep.
func TestStepLandsAFallingBox(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	boxId := boxOnGround(t, worldId, QMustParse("0.05"))
	box := getBodyFullId(w, boxId)

	dt := stepDt()
	for range 120 {
		worldId.Step(dt, 4)
	}

	sim := getBodySim(w, box)
	tolerance := QMustParse("0.01")
	if !withinQ(posY(sim.center), QHalf(), tolerance) {
		t.Errorf("the box rests at y %v, want 0.5", sim.center.Y)
	}
	if box.setIndex < firstSleepingSet {
		t.Errorf("the box is in set %d, want a sleeping set", box.setIndex)
	}
	c := &w.contacts[0]
	if c.flags&contactTouchingFlag == 0 || c.islandId == nullIndex {
		t.Errorf("the contact is not touching inside an island")
	}
	validateSolverSets(w)
}

// heavyBox adds a unit box of 200000 kg at the position, with the velocity.
// Its inverse mass is below the lane window of the fixed contact grid.
func heavyBox(worldId WorldId, position, velocity Vec2) BodyId {
	boxDef := DefaultBodyDef()
	boxDef.Type = DynamicBody
	boxDef.Position = ToPos(position)
	boxDef.LinearVelocity = velocity
	boxId := CreateBody(worldId, &boxDef)
	shapeDef := DefaultShapeDef()
	shapeDef.Density = QFromInt(200000)
	unit := MakeBox(QHalf(), QHalf())
	CreatePolygonShape(boxId, &shapeDef, &unit)
	return boxId
}

// wideGround adds a static 20 m ground with its top at y = 0.
func wideGround(worldId WorldId) {
	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: QHalf().Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(10), QHalf())
	CreatePolygonShape(groundId, &shapeDef, &ground)
}

// buildFastLanding drops a 100 kg unit box onto the ground at 800 m/s, above
// the default speed cap. The box stays inside the lane window.
func buildFastLanding(t *testing.T, worldId WorldId) {
	t.Helper()
	worldId.SetMaxLinearSpeed(QFromInt(1000))
	wideGround(worldId)
	boxDef := DefaultBodyDef()
	boxDef.Type = DynamicBody
	boxDef.Position = ToPos(Vec2{Y: QHalf().Add(QMustParse("0.01"))})
	boxDef.LinearVelocity = Vec2{Y: QFromInt(-800)}
	boxId := CreateBody(worldId, &boxDef)
	shapeDef := DefaultShapeDef()
	shapeDef.Density = QFromInt(100)
	unit := MakeBox(QHalf(), QHalf())
	CreatePolygonShape(boxId, &shapeDef, &unit)
}

// TestFastLandingTotalsPassQ16 pins what the fast landing exercises: no
// contact value saturates, and the totals of the landing step pass the Q16
// range of the contact grid.
func TestFastLandingTotalsPassQ16(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	buildFastLanding(t, worldId)

	before := saturationCount()
	worldId.Step(stepDt(), 4)
	if n := saturationCount() - before; n != 0 {
		t.Fatalf("the landing saturated %d times", n)
	}

	q16Range := QFromInt(1 << 15)
	points := 0
	for i := range w.contacts {
		c := &w.contacts[i]
		if c.setIndex != awakeSet {
			continue
		}
		m := &getContactSim(w, c).manifold
		for k := range m.PointCount {
			if total := m.Points[k].TotalNormalImpulse; !total.Greater(q16Range) {
				t.Errorf("point %d: the total impulse is %v, want above %v", k, total, q16Range)
			}
			points++
		}
	}
	if points != 2 {
		t.Fatalf("the landing has %d points, want 2", points)
	}
}

// TestHeavyBoxRestsOnTheGround lands a 200000 kg box and slides another one
// to a stop. A contact grid without the range for the inverse mass would let
// the box sink or drift.
func TestHeavyBoxRestsOnTheGround(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: QHalf().Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(5), QHalf())
	CreatePolygonShape(groundId, &shapeDef, &ground)
	fallId := heavyBox(worldId, Vec2{X: QFromInt(-2), Y: QHalf().Add(QMustParse("0.05"))}, Vec2{})
	slideId := heavyBox(worldId, Vec2{X: QFromInt(2), Y: QHalf()}, Vec2{X: QHalf()})

	dt := stepDt()
	for range 120 {
		worldId.Step(dt, 4)
	}

	tolerance := QMustParse("0.01")
	for _, boxId := range []BodyId{fallId, slideId} {
		box := getBodyFullId(w, boxId)
		sim := getBodySim(w, box)
		if !withinQ(posY(sim.center), QHalf(), tolerance) {
			t.Errorf("box %v rests at y %v, want 0.5", boxId, sim.center.Y)
		}
		if box.setIndex < firstSleepingSet {
			t.Errorf("box %v is in set %d, want a sleeping set", boxId, box.setIndex)
		}
	}
	slide := getBodySim(w, getBodyFullId(w, slideId))
	if !QFromInt(2).Less(posX(slide.center)) || !posX(slide.center).Less(QFromInt(3)) {
		t.Errorf("the pushed box stopped at x %v, want inside (2, 3)", slide.center.X)
	}
}

// TestStepReportsBeginAndEndTouch pins the contact events: the begin
// event arrives on the step of the touch with a contact id whose manifold
// holds the solved impulses, and the end event arrives on the step of the
// separation with the same id.
func TestStepReportsBeginAndEndTouch(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	boxId := boxOnGround(t, worldId, QZero())
	box := getBodyFullId(w, boxId)

	dt := stepDt()
	worldId.Step(dt, 4)

	events := worldId.GetContactEvents()
	if len(events.BeginEvents) != 1 || len(events.EndEvents) != 0 || len(events.HitEvents) != 0 {
		t.Fatalf("the first step reports %d begin, %d end and %d hit events, want 1, 0 and 0", len(events.BeginEvents), len(events.EndEvents), len(events.HitEvents))
	}
	begin := events.BeginEvents[0]
	if begin.ShapeIdB != shapeIdOf(w, firstShape(w, boxId)) {
		t.Errorf("the begin event names the wrong shape")
	}
	if !begin.ContactId.IsValid() {
		t.Fatalf("the begin event contact id %+v is not valid", begin.ContactId)
	}
	data := begin.ContactId.GetData()
	if data.ContactId != begin.ContactId || data.ShapeIdA != begin.ShapeIdA || data.ShapeIdB != begin.ShapeIdB {
		t.Errorf("the contact data %+v does not match the begin event %+v", data, begin)
	}
	if data.Manifold.PointCount == 0 || !QZero().Less(data.Manifold.Points[0].NormalImpulse) {
		t.Errorf("the contact manifold has %d points and impulse %v, want points and a positive impulse", data.Manifold.PointCount, data.Manifold.Points[0].NormalImpulse)
	}

	worldId.Step(dt, 4)
	if len(worldId.GetContactEvents().BeginEvents) != 0 {
		t.Errorf("the second step repeats the begin event")
	}

	// Lift the box out of the speculative margin. The bounds refresh on
	// the next finalize, so the contact survives that step and separates.
	sim := getBodySim(w, box)
	lift := QOne()
	sim.center = ToPos(ToVec2(sim.center).Add(Vec2{Y: lift}))
	sim.transform.P = ToPos(ToVec2(sim.transform.P).Add(Vec2{Y: lift}))
	getBodyState(w, box).linearVelocity = Vec2{Y: QFromInt(5)}
	worldId.Step(dt, 4)

	events = worldId.GetContactEvents()
	if len(events.EndEvents) != 1 {
		t.Fatalf("the lift step reports %d end events, want 1", len(events.EndEvents))
	}
	if events.EndEvents[0].ShapeIdB != shapeIdOf(w, firstShape(w, boxId)) {
		t.Errorf("the end event names the wrong shape")
	}
	if events.EndEvents[0].ContactId != begin.ContactId {
		t.Errorf("the end event contact id %+v differs from the begin id %+v", events.EndEvents[0].ContactId, begin.ContactId)
	}
	c := &w.contacts[0]
	if c.flags&contactTouchingFlag != 0 || c.colorIndex != nullIndex || c.islandId != nullIndex {
		t.Errorf("the contact still touches after the lift")
	}
	validateSolverSets(w)
}

// TestContactIdGoesStaleWhenTheSlotIsReused checks that a held contact id
// stops being valid once its contact is destroyed, even after a new contact
// takes the same slot.
func TestContactIdGoesStaleWhenTheSlotIsReused(t *testing.T) {
	worldId := createTestWorld(t)
	boxId := boxOnGround(t, worldId, QZero())
	worldId.Step(stepDt(), 4)

	events := worldId.GetContactEvents()
	if len(events.BeginEvents) != 1 {
		t.Fatalf("begin events = %d, want 1", len(events.BeginEvents))
	}
	held := events.BeginEvents[0].ContactId

	DestroyBody(boxId)
	if held.IsValid() {
		t.Fatal("the contact id stays valid after the body is destroyed")
	}

	boxOnGround(t, worldId, QZero())
	worldId.Step(stepDt(), 4)
	var fresh ContactId
	for _, begin := range worldId.GetContactEvents().BeginEvents {
		if begin.ContactId.index1 == held.index1 {
			fresh = begin.ContactId
		}
	}
	if fresh.IsNull() {
		t.Fatalf("no new contact took the reused slot %d", held.index1)
	}
	if held.IsValid() || !fresh.IsValid() {
		t.Errorf("held valid = %v and fresh valid = %v, want false and true", held.IsValid(), fresh.IsValid())
	}
	if LoadContactId(StoreContactId(fresh)) != fresh {
		t.Error("the contact id does not survive a store and load")
	}
	if (ContactId{}).IsValid() || !(ContactId{}).IsNull() {
		t.Error("the zero contact id is not null")
	}
}

// TestStepDestroysADisjointContact pins the disjoint branch: once the fat
// bounds stop overlapping, the collide pass destroys the contact.
func TestStepDestroysADisjointContact(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	boxId := boxOnGround(t, worldId, QZero())
	box := getBodyFullId(w, boxId)

	dt := stepDt()
	worldId.Step(dt, 4)
	if w.contactIdPool.IdCount() != 1 {
		t.Fatalf("the contact did not survive the first step")
	}

	// Carry the box far away. The finalize of this step refreshes the
	// bounds; the collide of the next step sees no overlap.
	sim := getBodySim(w, box)
	far := QFromInt(20)
	sim.center = ToPos(ToVec2(sim.center).Add(Vec2{Y: far}))
	sim.transform.P = ToPos(ToVec2(sim.transform.P).Add(Vec2{Y: far}))
	getBodyState(w, box).linearVelocity = Vec2{Y: QFromInt(5)}
	worldId.Step(dt, 4)
	worldId.Step(dt, 4)

	if w.contactIdPool.IdCount() != 0 || w.broadPhase.pairSet.Count != 0 {
		t.Errorf("the disjoint contact survives: %d contacts and %d pairs", w.contactIdPool.IdCount(), w.broadPhase.pairSet.Count)
	}
	if len(worldId.GetContactEvents().EndEvents) != 0 {
		t.Errorf("a disjoint contact that never touched reported an end event")
	}
	validateSolverSets(w)
}

// TestStepReportsMoveEvents pins the body events: every awake body reports
// its transform, and the step that puts it to sleep flags the event.
func TestStepReportsMoveEvents(t *testing.T) {
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)

	restingId := addDynamicBox(t, worldId, v2(3, 0))
	resting := getBodyFullId(w, restingId)

	dt := stepDt()
	worldId.Step(dt, 4)
	events := worldId.GetBodyEvents()
	if len(events.MoveEvents) != 1 {
		t.Fatalf("the step reports %d move events, want 1", len(events.MoveEvents))
	}
	move := events.MoveEvents[0]
	if move.BodyId != restingId || move.FellAsleep || move.Transform.P != ToPos(v2(3, 0)) {
		t.Errorf("the move event is %+v", move)
	}

	const maxSleepSteps = 62
	sleepStep := 0
	for step := 2; step <= maxSleepSteps; step++ {
		worldId.Step(dt, 4)
		events = worldId.GetBodyEvents()
		if len(events.MoveEvents) != 1 {
			t.Fatalf("step %d reports %d move events before sleep, want 1", step, len(events.MoveEvents))
		}
		move = events.MoveEvents[0]
		if move.BodyId != restingId || move.Transform.P != ToPos(v2(3, 0)) {
			t.Fatalf("step %d move event is %+v", step, move)
		}
		if move.FellAsleep {
			sleepStep = step
			break
		}
	}
	if sleepStep == 0 {
		t.Fatalf("no sleep event within %d steps; last move events %+v", maxSleepSteps, events.MoveEvents)
	}
	t.Logf("body slept on step %d", sleepStep)
	if resting.setIndex < firstSleepingSet {
		t.Errorf("the body is in set %d, want a sleeping set", resting.setIndex)
	}

	worldId.Step(dt, 4)
	if len(worldId.GetBodyEvents().MoveEvents) != 0 {
		t.Errorf("a sleeping body reports a move event")
	}
}

// TestStepKeepsAZeroContactFrequencyFinite pins the zero frequency guard of
// makeSoft: a zero contact frequency gives a zero softness, the contact
// speed stays the world setting, and the step stays finite.
func TestStepKeepsAZeroContactFrequencyFinite(t *testing.T) {
	def := DefaultWorldDef()
	def.ContactHertz = QZero()
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)
	boxId := boxOnGround(t, worldId, QZero())

	worldId.Step(stepDt(), 4)
	if !w.contactSpeed.Eq(def.MaxContactPushSpeed) {
		t.Errorf("the contact speed is %v, want %v", w.contactSpeed, def.MaxContactPushSpeed)
	}
	if p := boxId.GetPosition(); !IsValidVec2(ToVec2(p)) {
		t.Errorf("the box position is %v", p)
	}
}

// validateWorld runs every validator of the reference that the port has.
func validateWorld(w *world) {
	validateSolverSets(w)
	validateConnectivity(w)
	validateContacts(w)
}

// TestStepReportsAHitEvent pins the hit event: a box that falls from half
// a metre and lands faster than the threshold reports one hit on the
// contact normal. The broadphase creates the contact on the way down.
func TestStepReportsAHitEvent(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	boxId := boxOnGround(t, worldId, QHalf())
	getBodyState(w, getBodyFullId(w, boxId)).linearVelocity = Vec2{Y: QFromInt(-3)}

	dt := stepDt()
	for range 30 {
		worldId.Step(dt, 4)
		events := worldId.GetContactEvents()
		if len(events.HitEvents) == 0 {
			continue
		}
		if len(events.HitEvents) != 1 {
			t.Fatalf("the landing step reports %d hit events, want 1", len(events.HitEvents))
		}
		hit := events.HitEvents[0]
		if hit.ShapeIdB != shapeIdOf(w, firstShape(w, boxId)) {
			t.Errorf("the hit event names the wrong shape")
		}
		if !w.hitEventThreshold.Less(hit.ApproachSpeed) {
			t.Errorf("approach speed = %v, want above the threshold %v", hit.ApproachSpeed, w.hitEventThreshold)
		}
		if !hit.Normal.Y.Eq(QOne()) || !withinQ(posY(hit.Point), QZero(), QMustParse("0.05")) {
			t.Errorf("hit normal %v at %v, want the ground normal near y = 0", hit.Normal, hit.Point)
		}
		validateWorld(w)
		return
	}
	t.Fatal("no hit event in 30 steps")
}

// TestStepOrdersEventsByContactId pins the event order: begin, hit and end
// events follow the contact id, which follows the creation order.
func TestStepOrdersEventsByContactId(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)

	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: QHalf().Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	shapeDef.EnableContactEvents = true
	shapeDef.EnableHitEvents = true
	ground := MakeBox(QFromInt(5), QHalf())
	CreatePolygonShape(groundId, &shapeDef, &ground)

	unit := MakeBox(QHalf(), QHalf())
	// The right box is created first, so the creation order of the
	// contacts, not the position, decides the event order. Both fall from
	// half a metre with the same speed, so the broadphase creates their
	// contacts in one step, in body order.
	var bodies [2]BodyId
	var shapes [2]ShapeId
	for i, x := range []int{3, 0} {
		boxDef := DefaultBodyDef()
		boxDef.Type = DynamicBody
		boxDef.Position = ToPos(Vec2{X: QFromInt(x), Y: QOne()})
		bodies[i] = CreateBody(worldId, &boxDef)
		shapes[i] = CreatePolygonShape(bodies[i], &shapeDef, &unit)
		getBodyState(w, getBodyFullId(w, bodies[i])).linearVelocity = Vec2{Y: QFromInt(-3)}
	}

	dt := stepDt()
	events := worldId.GetContactEvents()
	for range 30 {
		worldId.Step(dt, 4)
		events = worldId.GetContactEvents()
		if len(events.BeginEvents) == 2 {
			break
		}
	}
	if len(events.BeginEvents) != 2 || events.BeginEvents[0].ShapeIdB != shapes[0] || events.BeginEvents[1].ShapeIdB != shapes[1] {
		t.Fatalf("the begin events do not follow the contact ids")
	}
	if len(events.HitEvents) != 2 || events.HitEvents[0].ShapeIdB != shapes[0] || events.HitEvents[1].ShapeIdB != shapes[1] {
		t.Fatalf("the hit events do not follow the contact ids: %d events", len(events.HitEvents))
	}

	// Lift both boxes out of the speculative margin.
	for i := range bodies {
		b := getBodyFullId(w, bodies[i])
		sim := getBodySim(w, b)
		sim.center = ToPos(ToVec2(sim.center).Add(Vec2{Y: QOne()}))
		sim.transform.P = ToPos(ToVec2(sim.transform.P).Add(Vec2{Y: QOne()}))
		getBodyState(w, b).linearVelocity = Vec2{Y: QFromInt(5)}
	}
	worldId.Step(dt, 4)
	events = worldId.GetContactEvents()
	if len(events.EndEvents) != 2 || events.EndEvents[0].ShapeIdB != shapes[0] || events.EndEvents[1].ShapeIdB != shapes[1] {
		t.Fatalf("the end events do not follow the contact ids: %d events", len(events.EndEvents))
	}
	validateWorld(w)
}

// TestSmallPyramidStaysStable pins the scene of the plan: a five-row pyramid
// keeps its top box in place for one hundred steps, falls asleep, passes
// every validator and yields the same checksum in a second build.
func TestSmallPyramidStaysStable(t *testing.T) {
	const rows = 5
	run := func() (uint64, Q, int) {
		worldId := createTestWorld(t)
		w := getWorldFromId(worldId)
		topId := buildPyramid(worldId, rows)
		dt := stepDt()
		for range 100 {
			worldId.Step(dt, 4)
		}
		validateWorld(w)
		top := getBodyFullId(w, topId)
		return Checksum(worldId), posY(getBodySim(w, top).center), top.setIndex
	}

	first, topY, setIndex := run()
	second, _, _ := run()
	if first != second {
		t.Errorf("two builds of the pyramid differ: %d and %d", first, second)
	}
	want := QHalf().Mul(QFromInt(2*rows - 1))
	if !withinQ(topY, want, QMustParse("0.02")) {
		t.Errorf("the top box rests at y = %v, want %v", topY, want)
	}
	if setIndex < firstSleepingSet {
		t.Errorf("the pyramid is in set %d, want a sleeping set", setIndex)
	}
}

// TestStepLandsABoxOnAChainSegment runs the chain segment against polygon
// pair through the whole pipeline: the box falls on a chain floor, rests
// on it and the world stays valid.
func TestStepLandsABoxOnAChainSegment(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)

	// The chain normal points to the right of p1->p2, so the floor runs
	// from right to left to face up.
	groundDef := DefaultBodyDef()
	groundId := CreateBody(worldId, &groundDef)
	chainDef := DefaultChainDef()
	chainDef.Points = []Vec2{
		{X: QFromInt(5)},
		{X: QFromInt(-5)},
	}
	chainDef.Ghost1, chainDef.Ghost2 = Vec2{X: QFromInt(6)}, Vec2{X: QFromInt(-6)}
	CreateChain(groundId, &chainDef)

	boxId := addDynamicBox(t, worldId, Vec2{Y: QFromInt(2)})
	box := getBodyFullId(w, boxId)

	dt := stepDt()
	for range 120 {
		worldId.Step(dt, 4)
		validateWorld(w)
	}

	// The helper box has a half extent of one, so it rests with its
	// center one unit above the floor.
	sim := getBodySim(w, box)
	tolerance := QMustParse("0.01")
	if !posY(sim.center).Sub(QOne()).Abs().Less(tolerance) {
		t.Fatalf("box center %v, want y near 1", sim.center)
	}
	if box.contactCount != 1 {
		t.Fatalf("contact count %d, want 1", box.contactCount)
	}
}

// continuousWorld builds a world without gravity so a fast body keeps
// its line of flight.
func continuousWorld(t *testing.T, enableContinuous bool) WorldId {
	t.Helper()
	def := DefaultWorldDef()
	def.Gravity = Vec2Zero()
	def.EnableContinuous = enableContinuous
	worldId := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(worldId) })
	return worldId
}

// addPlate creates a body with a thin box: a tenth of a metre wide and
// two metres tall.
func addPlate(t *testing.T, worldId WorldId, bodyType BodyType, x int) BodyId {
	t.Helper()
	bodyDef := DefaultBodyDef()
	bodyDef.Type = bodyType
	bodyDef.Position = ToPos(v2(x, 0))
	bodyId := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	plate := MakeBox(QFromRatio(1, 20), QOne())
	CreatePolygonShape(bodyId, &shapeDef, &plate)
	return bodyId
}

// addProjectile creates a small dynamic box that crosses more than three
// metres per step, well over half its extent.
func addProjectile(t *testing.T, worldId WorldId, isBullet bool) BodyId {
	t.Helper()
	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = ToPos(Vec2{X: QMustParse("3.5")})
	bodyDef.LinearVelocity = v2(200, 0)
	bodyDef.IsBullet = isBullet
	bodyId := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QFromRatio(1, 10))
	CreatePolygonShape(bodyId, &shapeDef, &box)
	return bodyId
}

func bodyX(worldId WorldId, bodyId BodyId) Q {
	w := getWorldFromId(worldId)
	return posX(getBodyTransformQuick(w, getBodyFullId(w, bodyId)).P)
}

// TestStepStopsAFastBodyAtAStaticPlate pins the continuous stage: a fast
// box that would cross a thin static plate in one step stops at its face
// instead. With the stage disabled the same box tunnels through.
func TestStepStopsAFastBodyAtAStaticPlate(t *testing.T) {
	// The plate face sits at x = 4.95 and the box half extent is 0.1.
	face := QMustParse("4.85")

	t.Run("continuous", func(t *testing.T) {
		worldId := continuousWorld(t, true)
		addPlate(t, worldId, StaticBody, 5)
		boxId := addProjectile(t, worldId, false)

		worldId.Step(stepDt(), 4)
		w := getWorldFromId(worldId)
		validateWorld(w)

		x := bodyX(worldId, boxId)
		if !x.Less(face) || !QMustParse("4.8").Less(x) {
			t.Fatalf("x %v, want just under %v", x, face)
		}
		if sim := getBodySim(w, getBodyFullId(w, boxId)); sim.flags&bodyIsFast == 0 {
			t.Fatal("the box is not marked fast")
		}

		// The next step lands the speculative contact and the box rests.
		worldId.Step(stepDt(), 4)
		validateWorld(w)
		if x := bodyX(worldId, boxId); !x.Less(face) {
			t.Fatalf("x %v after the second step, want under %v", x, face)
		}
	})

	t.Run("discrete", func(t *testing.T) {
		worldId := continuousWorld(t, false)
		addPlate(t, worldId, StaticBody, 5)
		boxId := addProjectile(t, worldId, false)

		worldId.Step(stepDt(), 4)

		if x := bodyX(worldId, boxId); !QFromInt(6).Less(x) {
			t.Fatalf("x %v, want past the plate", x)
		}
	})
}

// TestStepBulletStopsAtADynamicPlate pins the bullet path: only a bullet
// sweeps the dynamic tree, so a plain fast body passes a dynamic plate
// while a bullet stops at it and pushes it.
func TestStepBulletStopsAtADynamicPlate(t *testing.T) {
	t.Run("bullet", func(t *testing.T) {
		worldId := continuousWorld(t, true)
		plateId := addPlate(t, worldId, DynamicBody, 5)
		boxId := addProjectile(t, worldId, true)

		worldId.Step(stepDt(), 4)
		w := getWorldFromId(worldId)
		validateWorld(w)

		x := bodyX(worldId, boxId)
		if !x.Less(QMustParse("4.85")) || !QMustParse("4.8").Less(x) {
			t.Fatalf("x %v, want just under 4.85", x)
		}

		// The contact forms on the next step and the plate takes the hit.
		worldId.Step(stepDt(), 4)
		worldId.Step(stepDt(), 4)
		validateWorld(w)
		if plateX := bodyX(worldId, plateId); !QFromInt(5).Less(plateX) {
			t.Fatalf("plate x %v, want pushed past 5", plateX)
		}
		if x := bodyX(worldId, boxId); !x.Less(bodyX(worldId, plateId)) {
			t.Fatalf("box x %v passed the plate", x)
		}
	})

	t.Run("not a bullet", func(t *testing.T) {
		worldId := continuousWorld(t, true)
		addPlate(t, worldId, DynamicBody, 5)
		boxId := addProjectile(t, worldId, false)

		worldId.Step(stepDt(), 4)

		if x := bodyX(worldId, boxId); !QFromInt(6).Less(x) {
			t.Fatalf("x %v, want past the plate", x)
		}
	})
}

// TestStepFastBodyCrossesAChainJunction pins the side test of the
// continuous stage: a fast box that lands on a chain from above stops at
// the floor, then slides across the junction of two collinear segments.
// A wrong sign in the side test lets the box tunnel through the floor.
func TestStepFastBodyCrossesAChainJunction(t *testing.T) {
	worldId := continuousWorld(t, true)
	w := getWorldFromId(worldId)

	// The chain normal points to the right of p1->p2, so each floor
	// segment runs from right to left to face up. The junction is x = 8.
	groundDef := DefaultBodyDef()
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	chainDef := DefaultChainDef()
	chainDef.Points = []Vec2{
		{X: QFromInt(20)},
		{X: QFromInt(8)},
		{X: QFromInt(-10)},
	}
	chainDef.Ghost1, chainDef.Ghost2 = Vec2{X: QFromInt(30)}, Vec2{X: QFromInt(-20)}
	CreateChain(groundId, &chainDef)

	// The box has a half extent of 0.1. It crosses more than three metres
	// and falls one metre per step, so it reaches the floor two metres
	// before the junction.
	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = ToPos(Vec2{X: QFromInt(6), Y: QMustParse("0.6")})
	bodyDef.LinearVelocity = v2(200, -60)
	boxId := CreateBody(worldId, &bodyDef)
	boxShape := MakeSquare(QFromRatio(1, 10))
	CreatePolygonShape(boxId, &shapeDef, &boxShape)
	box := getBodyFullId(w, boxId)

	junction := QFromInt(8)
	for range 3 {
		worldId.Step(stepDt(), 4)
		validateWorld(w)
	}

	if x := bodyX(worldId, boxId); !junction.Less(x) {
		t.Fatalf("x %v, want past the junction at %v", x, junction)
	}
	if y := posY(getBodyTransformQuick(w, box).P); !QZero().Less(y) {
		t.Fatalf("y %v, want the box above the floor", y)
	}
	state := getBodyState(w, box)
	if !QFromInt(100).Less(state.linearVelocity.X) {
		t.Fatalf("velocity x %v, want the box still moving", state.linearVelocity.X)
	}
}

// TestStepSwingsAPendulum pins the joint stages inside Step: a box on a
// revolute joint one unit from a static pivot swings under gravity, the
// arm keeps its length within two linear slops on every step, and no
// operation saturates.
func TestStepSwingsAPendulum(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)

	pivotDef := DefaultBodyDef()
	pivotId := CreateBody(worldId, &pivotDef)

	bobDef := DefaultBodyDef()
	bobDef.Type = DynamicBody
	bobDef.Position = ToPos(Vec2{X: QOne()})
	bobId := CreateBody(worldId, &bobDef)
	shapeDef := DefaultShapeDef()
	bob := MakeSquare(QMustParse("0.1"))
	CreatePolygonShape(bobId, &shapeDef, &bob)

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA = pivotId
	def.Base.BodyIdB = bobId
	def.Base.LocalFrameB.P = Vec2{X: QOne().Neg()}
	CreateRevoluteJoint(worldId, &def)

	resetSaturationCount()
	body := getBodyFullId(w, bobId)
	slack := linearSlop.Add(linearSlop)
	one := QOne()
	lowest := QZero()
	dt := stepDt()
	for i := range 120 {
		worldId.Step(dt, 4)
		center := getBodySim(w, body).center
		arm := ToVec2(center).Len()
		if !withinQ(arm, one, slack) {
			t.Fatalf("step %d: the arm is %v long, want 1", i, arm)
		}
		lowest = lowest.Min(posY(center))
	}
	if !lowest.Less(QMustParse("-0.9")) {
		t.Errorf("the bob only fell to y = %v", lowest)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestStepPullsTheRopeTight pins the distance joint inside Step: two
// circles two units apart on a rigid rope of length one converge to one
// unit and no operation saturates.
func TestStepPullsTheRopeTight(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec2Zero()
	worldId := CreateWorld(&worldDef)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)

	idA := addDynamicCircle(t, worldId, v2(0, 0))
	idB := addDynamicCircle(t, worldId, v2(2, 0))
	def := DefaultDistanceJointDef()
	def.Base.BodyIdA = idA
	def.Base.BodyIdB = idB
	def.Length = QOne()
	CreateDistanceJoint(worldId, &def)

	resetSaturationCount()
	bodyA := getBodyFullId(w, idA)
	bodyB := getBodyFullId(w, idB)
	dt := stepDt()
	for range 60 {
		worldId.Step(dt, 4)
	}
	gap := SubPos(getBodySim(w, bodyB).center, getBodySim(w, bodyA).center).Len()
	if !withinQ(gap, QOne(), linearSlop.Add(linearSlop)) {
		t.Errorf("the rope is %v long, want 1", gap)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestStepSlidesToTheStop pins the prismatic joint inside Step: a box on
// the x axis of a static ground, limited to [0, 1], slides under a lateral
// gravity and stops at one, still on the axis, and no operation saturates.
func TestStepSlidesToTheStop(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec2{X: QFromInt(10)}
	worldId := CreateWorld(&worldDef)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)

	groundDef := DefaultBodyDef()
	groundId := CreateBody(worldId, &groundDef)
	boxId := addDynamicCircle(t, worldId, v2(0, 0))

	def := DefaultPrismaticJointDef()
	def.Base.BodyIdA = groundId
	def.Base.BodyIdB = boxId
	def.EnableLimit = true
	def.LowerTranslation = QZero()
	def.UpperTranslation = QOne()
	CreatePrismaticJoint(worldId, &def)

	resetSaturationCount()
	body := getBodyFullId(w, boxId)
	slack := linearSlop.Add(linearSlop)
	dt := stepDt()
	for range 120 {
		worldId.Step(dt, 4)
	}
	center := getBodySim(w, body).center
	if !withinQ(posX(center), QOne(), slack) || !withinQ(posY(center), QZero(), slack) {
		t.Errorf("the box rests at %v, want (1, 0)", center)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestStepSettlesTheSuspension pins the wheel joint inside Step: a circle
// half a unit above the ground origin, on a vertical spring of two hertz
// without gravity, settles back onto the anchor within two linear slops,
// and no operation saturates.
func TestStepSettlesTheSuspension(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec2Zero()
	worldId := CreateWorld(&worldDef)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)

	groundDef := DefaultBodyDef()
	groundId := CreateBody(worldId, &groundDef)
	wheelId := addDynamicCircle(t, worldId, Vec2{Y: QHalf()})

	def := DefaultWheelJointDef()
	def.Base.BodyIdA = groundId
	def.Base.BodyIdB = wheelId
	def.Hertz = QFromInt(2)
	CreateWheelJoint(worldId, &def)

	resetSaturationCount()
	body := getBodyFullId(w, wheelId)
	slack := linearSlop.Add(linearSlop)
	dt := stepDt()
	for range 240 {
		worldId.Step(dt, 4)
	}
	center := getBodySim(w, body).center
	if !withinQ(posX(center), QZero(), slack) || !withinQ(posY(center), QZero(), slack) {
		t.Errorf("the wheel rests at %v, want (0, 0)", center)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestStepWeldsTwoBoxes pins the weld joint inside Step: two small boxes
// welded side by side fall together while the second one starts with a
// spin. After 60 steps the relative angle is below 1e-4 turn, the centers
// stay one unit apart within two linear slops, and no operation saturates.
func TestStepWeldsTwoBoxes(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)

	makeBox := func(position Vec2) BodyId {
		def := DefaultBodyDef()
		def.Type = DynamicBody
		def.Position = ToPos(position)
		id := CreateBody(worldId, &def)
		shapeDef := DefaultShapeDef()
		box := MakeSquare(QMustParse("0.25"))
		CreatePolygonShape(id, &shapeDef, &box)
		return id
	}
	idA := makeBox(v2(0, 0))
	idB := makeBox(v2(1, 0))

	def := DefaultWeldJointDef()
	def.Base.BodyIdA = idA
	def.Base.BodyIdB = idB
	def.Base.LocalFrameA.P = Vec2{X: QHalf()}
	def.Base.LocalFrameB.P = Vec2{X: QHalf().Neg()}
	CreateWeldJoint(worldId, &def)

	bodyA := getBodyFullId(w, idA)
	bodyB := getBodyFullId(w, idB)
	getBodyState(w, bodyB).angularVelocity = QHalf()

	resetSaturationCount()
	dt := stepDt()
	for range 60 {
		worldId.Step(dt, 4)
	}
	simA := getBodySim(w, bodyA)
	simB := getBodySim(w, bodyB)
	angle := RelativeAngle(simA.transform.Q, simB.transform.Q).Abs()
	if !angle.Less(QMustParse("0.0001")) {
		t.Errorf("the relative angle is %v turn, want below 1e-4", angle)
	}
	gap := SubPos(simB.center, simA.center).Len()
	if !withinQ(gap, QOne(), linearSlop.Add(linearSlop)) {
		t.Errorf("the centers are %v apart, want 1", gap)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestStepDrivesToTheOffset pins the motor joint spring inside Step: a
// circle on a motor joint to the ground with the frame offset (1, 0) and a
// critically damped five hertz linear spring converges to x = 1 within two
// linear slops in 120 steps, and no operation saturates.
func TestStepDrivesToTheOffset(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec2Zero()
	worldId := CreateWorld(&worldDef)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)

	groundDef := DefaultBodyDef()
	groundId := CreateBody(worldId, &groundDef)
	circleId := addDynamicCircle(t, worldId, v2(0, 0))

	def := DefaultMotorJointDef()
	def.Base.BodyIdA = groundId
	def.Base.BodyIdB = circleId
	def.Base.LocalFrameA.P = Vec2{X: QOne()}
	def.LinearHertz = QFromInt(5)
	def.LinearDampingRatio = QOne()
	def.MaxSpringForce = QFromInt(1000)
	CreateMotorJoint(worldId, &def)

	resetSaturationCount()
	body := getBodyFullId(w, circleId)
	dt := stepDt()
	for range 120 {
		worldId.Step(dt, 4)
	}
	center := getBodySim(w, body).center
	slack := linearSlop.Add(linearSlop)
	if !withinQ(posX(center), QOne(), slack) || !withinQ(posY(center), QZero(), slack) {
		t.Errorf("the circle rests at %v, want (1, 0)", center)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestStepDragsToTheTarget pins the sample drag inside Step: a kinematic
// mouse body moves to (1, 0) through SetTargetTransform and pulls a circle
// on a 7.5 hertz motor joint spring, as in the upstream samples. The
// circle gets within 0.05 of the target in 60 steps without saturation.
func TestStepDragsToTheTarget(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec2Zero()
	worldId := CreateWorld(&worldDef)
	t.Cleanup(func() { DestroyWorld(worldId) })
	w := getWorldFromId(worldId)

	mouseDef := DefaultBodyDef()
	mouseDef.Type = KinematicBody
	mouseDef.EnableSleep = false
	mouseId := CreateBody(worldId, &mouseDef)
	circleId := addDynamicCircle(t, worldId, v2(0, 0))

	def := DefaultMotorJointDef()
	def.Base.BodyIdA = mouseId
	def.Base.BodyIdB = circleId
	def.LinearHertz = QMustParse("7.5")
	def.LinearDampingRatio = QOne()
	def.MaxSpringForce = QFromInt(1000)
	CreateMotorJoint(worldId, &def)
	target := Vec2{X: QOne()}

	resetSaturationCount()
	body := getBodyFullId(w, circleId)
	dt := stepDt()
	for range 60 {
		mouseId.SetTargetTransform(WorldTransform{P: ToPos(target), Q: RotIdentity()}, dt, true)
		worldId.Step(dt, 4)
	}
	center := getBodySim(w, body).center
	if gap := SubPos(center, ToPos(target)).Len(); !gap.Less(QMustParse("0.05")) {
		t.Errorf("the circle rests at %v, %v from the target", center, gap)
	}
	if n := saturationCount(); n != 0 {
		t.Errorf("%d operations saturated", n)
	}
	validateWorld(w)
}

// TestMoverStopsOnTheGround drives a mover capsule down onto a static
// ground box through CollideMover and SolvePlanes, without Step. The
// solver targets separation linearSlop (b2SolvePlanes adds linearSlop to
// the measured separation before pushing), so the capsule's rounded
// bottom settles at linearSlop above the ground surface.
func TestMoverStopsOnTheGround(t *testing.T) {
	worldId := createTestWorld(t)

	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: QHalf().Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(5), QHalf())
	CreatePolygonShape(groundId, &shapeDef, &ground)

	radius := QMustParse("0.3")
	mover := Capsule{
		Center1: Vec2{Y: radius},
		Center2: Vec2{Y: radius.Add(QHalf())},
		Radius:  radius,
	}
	// Bottom of the capsule starts a unit above the ground top (y = 0).
	start := QOne()
	mover.Center1.Y = mover.Center1.Y.Add(start)
	mover.Center2.Y = mover.Center2.Y.Add(start)

	targetDelta := Vec2{Y: QMustParse("-0.05")}
	var lastNormal Vec2

	for range 60 {
		var planes []CollisionPlane
		worldId.CollideMover(ToPos(Vec2{}), &mover, DefaultQueryFilter(), func(_ ShapeId, result *PlaneResult) bool {
			planes = append(planes, CollisionPlane{Plane: result.Plane, PushLimit: Huge, ClipVelocity: true})
			lastNormal = result.Plane.Normal
			return true
		})

		res := SolvePlanes(targetDelta, planes)
		mover.Center1 = mover.Center1.Add(res.Translation)
		mover.Center2 = mover.Center2.Add(res.Translation)
	}

	bottom := mover.Center1.Y.Sub(radius)
	slack := linearSlop.Add(linearSlop)
	if !withinQ(bottom, linearSlop, slack) {
		t.Errorf("the mover bottom rests at %v, want near linearSlop above the ground", bottom)
	}
	if !QMustParse("0.9").Less(lastNormal.Y) {
		t.Errorf("the collected plane normal is %v, want to point up", lastNormal)
	}
}

// preSolveScene builds a static plate at y=0, half-height one, under a
// dynamic box falling from y=5, with pre-solve events enabled on the box.
func preSolveScene(t *testing.T, worldId WorldId) BodyId {
	t.Helper()
	groundDef := DefaultBodyDef()
	groundDef.Type = StaticBody
	groundId := CreateBody(worldId, &groundDef)
	groundShapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(5), QOne())
	CreatePolygonShape(groundId, &groundShapeDef, &ground)

	boxDef := DefaultBodyDef()
	boxDef.Type = DynamicBody
	boxDef.Position = ToPos(v2(0, 5))
	boxId := CreateBody(worldId, &boxDef)
	boxShapeDef := DefaultShapeDef()
	boxShapeDef.EnablePreSolveEvents = true
	box := MakeSquare(QOne())
	CreatePolygonShape(boxId, &boxShapeDef, &box)
	return boxId
}

// TestPreSolveZeroPointsLetsTheBoxThrough locks down that a pre-solve
// callback that clears the point count suppresses the contact: the box
// falls through the plate instead of resting on it.
func TestPreSolveZeroPointsLetsTheBoxThrough(t *testing.T) {
	worldId := createTestWorld(t)
	worldId.SetPreSolveCallback(func(_, _ ShapeId, manifold *Manifold) { manifold.PointCount = 0 }, nil)
	boxId := preSolveScene(t, worldId)

	dt := stepDt()
	for range 90 {
		worldId.Step(dt, 4)
	}

	if y := posY(boxId.GetPosition()); !y.Less(QZero()) {
		t.Fatalf("box y = %v, want below the plate (fell through)", y)
	}
}

// TestPreSolveNoEditKeepsChecksum locks down that a pre-solve callback
// that edits nothing does not perturb the simulation: the checksum matches
// a run with no callback registered.
func TestPreSolveNoEditKeepsChecksum(t *testing.T) {
	dt := stepDt()

	plainId := createTestWorld(t)
	preSolveScene(t, plainId)
	for range 90 {
		plainId.Step(dt, 4)
	}
	want := Checksum(plainId)

	filteredId := createTestWorld(t)
	filteredId.SetPreSolveCallback(func(ShapeId, ShapeId, *Manifold) {}, nil)
	preSolveScene(t, filteredId)
	for range 90 {
		filteredId.Step(dt, 4)
	}
	if got := Checksum(filteredId); got != want {
		t.Fatalf("checksum with an always-true pre-solve = %d, want %d", got, want)
	}
}
