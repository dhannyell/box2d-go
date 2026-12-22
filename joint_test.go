package b2

import (
	"testing"
)

// This file tests the joint bookkeeping: the body lists, the set choice,
// the graph color and the contact filter. The solver stages have their
// own files.

// createEachJoint creates one joint of every type between two bodies and
// returns the ids in JointType order.
func createEachJoint(t *testing.T, worldId WorldId, idA, idB BodyId) [9]JointId {
	t.Helper()
	var ids [9]JointId

	distance := DefaultDistanceJointDef()
	distance.Base.BodyIdA, distance.Base.BodyIdB = idA, idB
	ids[DistanceJoint] = CreateDistanceJoint(worldId, &distance)

	filter := DefaultFilterJointDef()
	filter.Base.BodyIdA, filter.Base.BodyIdB = idA, idB
	ids[FilterJoint] = CreateFilterJoint(worldId, &filter)

	motor := DefaultMotorJointDef()
	motor.Base.BodyIdA, motor.Base.BodyIdB = idA, idB
	ids[MotorJoint] = CreateMotorJoint(worldId, &motor)

	mover := DefaultMoverJointDef()
	mover.Base.BodyIdA, mover.Base.BodyIdB = idA, idB
	ids[MoverJoint] = CreateMoverJoint(worldId, &mover)

	pogo := DefaultPogoJointDef()
	pogo.Base.BodyIdA, pogo.Base.BodyIdB = idA, idB
	ids[PogoJoint] = CreatePogoJoint(worldId, &pogo)

	prismatic := DefaultPrismaticJointDef()
	prismatic.Base.BodyIdA, prismatic.Base.BodyIdB = idA, idB
	ids[PrismaticJoint] = CreatePrismaticJoint(worldId, &prismatic)

	revolute := DefaultRevoluteJointDef()
	revolute.Base.BodyIdA, revolute.Base.BodyIdB = idA, idB
	ids[RevoluteJoint] = CreateRevoluteJoint(worldId, &revolute)

	weld := DefaultWeldJointDef()
	weld.Base.BodyIdA, weld.Base.BodyIdB = idA, idB
	ids[WeldJoint] = CreateWeldJoint(worldId, &weld)

	wheel := DefaultWheelJointDef()
	wheel.Base.BodyIdA, wheel.Base.BodyIdB = idA, idB
	ids[WheelJoint] = CreateWheelJoint(worldId, &wheel)

	return ids
}

// TestEachJointTypeTakesItsOwnColor pins the creation path of every type:
// the joint lands in the awake set, in a color of its own, with the sim
// type set and both body lists linked.
func TestEachJointTypeTakesItsOwnColor(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	idA := addDynamicCircle(t, worldId, v2(0, 0))
	idB := addDynamicCircle(t, worldId, v2(3, 0))

	ids := createEachJoint(t, worldId, idA, idB)

	seen := make(map[int]bool)
	for jointType, jointId := range ids {
		j := getJointFullId(w, jointId)
		if j.jointType != JointType(jointType) {
			t.Errorf("joint %d has type %d", jointType, j.jointType)
		}
		if j.setIndex != awakeSet || j.colorIndex == nullIndex || j.colorIndex == overflowIndex {
			t.Errorf("joint %d is in set %d color %d", jointType, j.setIndex, j.colorIndex)
		}
		if seen[j.colorIndex] {
			t.Errorf("joint %d shares color %d", jointType, j.colorIndex)
		}
		seen[j.colorIndex] = true
		js := getJointSim(w, j)
		if js.jointType != JointType(jointType) || js.jointId != j.jointId {
			t.Errorf("the sim of joint %d has type %d and id %d", jointType, js.jointType, js.jointId)
		}
	}

	bodyA := getBodyFullId(w, idA)
	bodyB := getBodyFullId(w, idB)
	if bodyA.jointCount != 9 || bodyB.jointCount != 9 {
		t.Errorf("the bodies count %d and %d joints, want 9", bodyA.jointCount, bodyB.jointCount)
	}
	if bodyA.islandId != bodyB.islandId {
		t.Errorf("the joints did not merge the islands")
	}
	validateWorld(w)

	for _, jointId := range ids {
		DestroyJoint(jointId)
	}
	if w.jointIdPool.IdCount() != 0 || bodyA.jointCount != 0 || bodyB.jointCount != 0 {
		t.Errorf("%d joints survive; the bodies count %d and %d", w.jointIdPool.IdCount(), bodyA.jointCount, bodyB.jointCount)
	}
	validateWorld(w)
}

// TestJointToAStaticBodyKeepsTheColorFree pins the color rule for joints
// with a static body: the joint goes to the awake set and only the
// dynamic body takes a bit in the color.
func TestJointToAStaticBodyKeepsTheColorFree(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	groundId := addStaticCircle(t, worldId, v2(0, -1))
	idA := addDynamicCircle(t, worldId, v2(0, 2))

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = groundId, idA
	jointId := CreateRevoluteJoint(worldId, &def)

	j := getJointFullId(w, jointId)
	ground := getBodyFullId(w, groundId)
	bodyA := getBodyFullId(w, idA)
	if j.setIndex != awakeSet || j.colorIndex == nullIndex {
		t.Fatalf("the joint is in set %d color %d", j.setIndex, j.colorIndex)
	}
	color := &w.constraintGraph.colors[j.colorIndex]
	if color.bodySet.GetBit(ground.id) || !color.bodySet.GetBit(bodyA.id) {
		t.Errorf("the color bits are wrong: ground %v, body %v", color.bodySet.GetBit(ground.id), color.bodySet.GetBit(bodyA.id))
	}
	if j.islandId != bodyA.islandId {
		t.Errorf("the joint is in island %d, the body in %d", j.islandId, bodyA.islandId)
	}
	validateWorld(w)
}

// TestJointBetweenStaticBodiesHasNoIsland pins the static branch: the
// joint lives in the static set and joins no island.
func TestJointBetweenStaticBodiesHasNoIsland(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	idA := addStaticCircle(t, worldId, v2(0, 0))
	idB := addStaticCircle(t, worldId, v2(2, 0))

	def := DefaultWeldJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = idA, idB
	jointId := CreateWeldJoint(worldId, &def)

	j := getJointFullId(w, jointId)
	if j.setIndex != staticSet || j.colorIndex != nullIndex || j.islandId != nullIndex {
		t.Errorf("the joint is in set %d color %d island %d", j.setIndex, j.colorIndex, j.islandId)
	}
	if len(w.solverSets[staticSet].jointSims) != 1 {
		t.Errorf("the static set holds %d joints", len(w.solverSets[staticSet].jointSims))
	}
	validateWorld(w)

	DestroyJoint(jointId)
	validateWorld(w)
}

// TestJointWakesTheSleepingBody pins the awake branch: a joint between an
// awake body and a sleeping body wakes the sleeping set.
func TestJointWakesTheSleepingBody(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	idA, _, sleepIndex := sleepPair(t, w, worldId)
	idC := addDynamicCircle(t, worldId, v2(5, 0))

	def := DefaultDistanceJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = idC, idA
	jointId := CreateDistanceJoint(worldId, &def)

	j := getJointFullId(w, jointId)
	bodyA := getBodyFullId(w, idA)
	if bodyA.setIndex != awakeSet {
		t.Errorf("body A stays in set %d", bodyA.setIndex)
	}
	if j.setIndex != awakeSet || j.colorIndex == nullIndex {
		t.Errorf("the joint is in set %d color %d", j.setIndex, j.colorIndex)
	}
	if sleepIndex < len(w.solverSets) && w.solverSets[sleepIndex].setIndex == sleepIndex {
		t.Errorf("the sleeping set %d survives", sleepIndex)
	}
	validateWorld(w)
}

// TestJointToASleepingBodySleeps pins the sleeping branch: a joint between
// a static body and a sleeping body joins the sleeping set, and the
// removal wakes the bodies, as b2DestroyJointInternal does in v3.2.
func TestJointToASleepingBodySleeps(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	groundId := addStaticCircle(t, worldId, v2(0, -2))
	idA, idB, sleepIndex := sleepPair(t, w, worldId)

	defA := DefaultRevoluteJointDef()
	defA.Base.BodyIdA, defA.Base.BodyIdB = groundId, idA
	jointIdA := CreateRevoluteJoint(worldId, &defA)
	defB := DefaultRevoluteJointDef()
	defB.Base.BodyIdA, defB.Base.BodyIdB = groundId, idB
	jointIdB := CreateRevoluteJoint(worldId, &defB)

	jA := getJointFullId(w, jointIdA)
	jB := getJointFullId(w, jointIdB)
	bodyA := getBodyFullId(w, idA)
	if jA.setIndex != sleepIndex || jA.localIndex != 0 || jB.localIndex != 1 {
		t.Fatalf("the joints are in set %d at %d and %d", jA.setIndex, jA.localIndex, jB.localIndex)
	}
	if jA.islandId != bodyA.islandId || bodyA.setIndex != sleepIndex {
		t.Errorf("the joint is in island %d and the body in %d, set %d", jA.islandId, bodyA.islandId, bodyA.setIndex)
	}
	validateWorld(w)

	// The removal wakes the island, so the other joint moves with it.
	destroyJointInternal(w, jA)
	if bodyA.setIndex != awakeSet || jB.setIndex != awakeSet {
		t.Errorf("destroyJointInternal left body A in set %d and joint B in set %d", bodyA.setIndex, jB.setIndex)
	}
	validateWorld(w)

	DestroyJoint(jointIdB)
	validateWorld(w)
}

// TestJointWithoutCollisionRemovesTheContact pins collideConnected: the
// joint destroys the contact that exists and shouldBodiesCollide rejects
// the pair so the broad phase creates no new one.
func TestJointWithoutCollisionRemovesTheContact(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	boxId := boxOnGround(t, worldId, QZero())
	box := getBodyFullId(w, boxId)
	groundId := BodyId{index1: 1, world0: w.worldId, generation: w.bodies[0].generation}

	dt := stepDt()
	worldId.Step(dt, 4)
	if w.contactIdPool.IdCount() != 1 {
		t.Fatalf("the contact did not survive the first step")
	}

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = groundId, boxId
	CreateRevoluteJoint(worldId, &def)

	if w.contactIdPool.IdCount() != 0 || box.contactCount != 0 {
		t.Errorf("the contact survives the joint: %d contacts", w.contactIdPool.IdCount())
	}
	if shouldBodiesCollide(w, &w.bodies[0], box) {
		t.Errorf("shouldBodiesCollide accepts the filtered pair")
	}
	worldId.Step(dt, 4)
	if w.contactIdPool.IdCount() != 0 {
		t.Errorf("the next step recreated the contact")
	}
	validateWorld(w)
}

// TestDestroyBodyDestroysItsJoints pins the body hook: the joints go away
// with the body and the other bodies count zero joints.
func TestDestroyBodyDestroysItsJoints(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	idA := addDynamicCircle(t, worldId, v2(0, 0))
	idB := addDynamicCircle(t, worldId, v2(3, 0))
	idC := addDynamicCircle(t, worldId, v2(6, 0))

	defAB := DefaultWeldJointDef()
	defAB.Base.BodyIdA, defAB.Base.BodyIdB = idA, idB
	CreateWeldJoint(worldId, &defAB)
	defAC := DefaultWeldJointDef()
	defAC.Base.BodyIdA, defAC.Base.BodyIdB = idA, idC
	CreateWeldJoint(worldId, &defAC)

	DestroyBody(idA)

	bodyB := getBodyFullId(w, idB)
	bodyC := getBodyFullId(w, idC)
	if w.jointIdPool.IdCount() != 0 || bodyB.jointCount != 0 || bodyC.jointCount != 0 {
		t.Errorf("%d joints survive; B counts %d, C counts %d", w.jointIdPool.IdCount(), bodyB.jointCount, bodyC.jointCount)
	}
	if bodyB.headJointKey != nullIndex || bodyC.headJointKey != nullIndex {
		t.Errorf("the body lists still point at a joint")
	}
	validateWorld(w)
}

// TestRevoluteClampsAFullTurnLimit pins the v3.2 limit rule: a limit past
// 0.99 half turns is clamped there, not rejected.
func TestRevoluteClampsAFullTurnLimit(t *testing.T) {
	worldId := createTestWorld(t)
	idA := addDynamicCircle(t, worldId, v2(0, 0))
	idB := addDynamicCircle(t, worldId, v2(3, 0))

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = idA, idB
	def.EnableLimit = true
	def.LowerAngle = QHalf().Neg()
	def.UpperAngle = QHalf()
	jointId := CreateRevoluteJoint(worldId, &def)

	want := QMustParse("0.495")
	tolerance := QMustParse("0.000001")
	if got := jointId.GetUpperLimit(); !withinQ(got, want, tolerance) {
		t.Errorf("upper limit = %v, want %v", got, want)
	}
	if got := jointId.GetLowerLimit(); !withinQ(got, want.Neg(), tolerance) {
		t.Errorf("lower limit = %v, want %v", got, want.Neg())
	}
}

func TestJointAccessorsRoundTrip(t *testing.T) {
	worldId := createTestWorld(t)
	idA := addDynamicCircle(t, worldId, v2(0, 0))
	idB := addDynamicCircle(t, worldId, v2(3, 0))

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = idA, idB
	jointId := CreateRevoluteJoint(worldId, &def)

	frameA := Transform{P: Vec2{X: QMustParse("0.25"), Y: QMustParse("-0.5")}, Q: MakeRot(QMustParse("0.125"))}
	frameB := Transform{P: Vec2{X: QMustParse("-0.75"), Y: QMustParse("0.125")}, Q: MakeRot(QMustParse("-0.25"))}
	hertz := QFromInt(30)
	dampingRatio := QMustParse("0.75")
	userData := "joint data"

	jointId.SetLocalFrameA(frameA)
	jointId.SetLocalFrameB(frameB)
	jointId.SetUserData(userData)
	jointId.SetCollideConnected(true)
	jointId.SetConstraintTuning(hertz, dampingRatio)

	checks := []struct {
		name string
		got  any
		want any
	}{
		{"local frame A", jointId.GetLocalFrameA(), frameA},
		{"local frame B", jointId.GetLocalFrameB(), frameB},
		{"user data", jointId.GetUserData(), userData},
		{"collide connected", jointId.GetCollideConnected(), true},
	}
	for _, check := range checks {
		if check.got != check.want {
			t.Errorf("%s = %v, want %v", check.name, check.got, check.want)
		}
	}
	gotHertz, gotDampingRatio := jointId.GetConstraintTuning()
	if !gotHertz.Eq(hertz) || !gotDampingRatio.Eq(dampingRatio) {
		t.Errorf("constraint tuning = (%v, %v), want (%v, %v)", gotHertz, gotDampingRatio, hertz, dampingRatio)
	}
}

// TestSetCollideConnectedTogglesContact checks contact events across filter changes.
func TestSetCollideConnectedTogglesContact(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyA := CreateBody(worldId, &bodyDef)
	bodyB := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	// Contact events must be enabled on both shapes for the transition assertions.
	shapeDef.EnableContactEvents = true
	box := MakeSquare(QHalf())
	shapeA := CreatePolygonShape(bodyA, &shapeDef, &box)
	shapeB := CreatePolygonShape(bodyB, &shapeDef, &box)
	w := getWorldFromId(worldId)

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = bodyA, bodyB
	jointId := CreateRevoluteJoint(worldId, &def)

	dt := stepDt()
	worldId.Step(dt, 4)
	if w.contactIdPool.IdCount() != 0 {
		t.Fatalf("the filtered boxes have %d contacts, want 0", w.contactIdPool.IdCount())
	}
	if events := worldId.GetContactEvents(); len(events.BeginEvents) != 0 {
		t.Fatalf("the filtered step reports %d begin events, want 0", len(events.BeginEvents))
	}

	jointId.SetCollideConnected(true)
	worldId.Step(dt, 4)
	events := worldId.GetContactEvents()
	if len(events.BeginEvents) != 1 {
		t.Fatalf("the enabled step reports %d begin events, want 1", len(events.BeginEvents))
	}
	begin := events.BeginEvents[0]
	if !((begin.ShapeIdA == shapeA && begin.ShapeIdB == shapeB) || (begin.ShapeIdA == shapeB && begin.ShapeIdB == shapeA)) {
		t.Fatalf("begin event shapes = %v/%v, want the two boxes", begin.ShapeIdA, begin.ShapeIdB)
	}

	jointId.SetCollideConnected(false)
	worldId.Step(dt, 4)
	events = worldId.GetContactEvents()
	if len(events.EndEvents) != 1 {
		t.Fatalf("the disabled step reports %d end events, want 1", len(events.EndEvents))
	}
	end := events.EndEvents[0]
	if !((end.ShapeIdA == shapeA && end.ShapeIdB == shapeB) || (end.ShapeIdA == shapeB && end.ShapeIdB == shapeA)) {
		t.Fatalf("end event shapes = %v/%v, want the two boxes", end.ShapeIdA, end.ShapeIdB)
	}
}

// TestGetConstraintForceMatchesWeight checks the settled support force under gravity.
func TestGetConstraintForceMatchesWeight(t *testing.T) {
	worldId := createTestWorld(t)
	g := QFromInt(10)
	worldId.SetGravity(Vec2{Y: g.Neg()})

	staticDef := DefaultBodyDef()
	staticId := CreateBody(worldId, &staticDef)
	dynamicDef := DefaultBodyDef()
	dynamicDef.Type = DynamicBody
	dynamicDef.Position = ToPos(Vec2{Y: QFromInt(-1)})
	dynamicDef.EnableSleep = false
	dynamicId := CreateBody(worldId, &dynamicDef)
	shapeDef := DefaultShapeDef()
	box := MakeSquare(QHalf())
	CreatePolygonShape(dynamicId, &shapeDef, &box)

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = staticId, dynamicId
	def.Base.LocalFrameB.P = Vec2{Y: QOne()}
	jointId := CreateRevoluteJoint(worldId, &def)

	for range 60 {
		worldId.Step(stepDt(), 4)
	}

	mass := dynamicId.GetMass()
	expected := mass.Mul(g)
	tolerance := QMustParse("0.01")
	if got := jointId.GetConstraintForce().Len(); !withinQ(got, expected, tolerance) {
		t.Errorf("constraint force = %v, want mass * g = %v", got, expected)
	}
}

// TestGetLinearAndAngularSeparation uses a zero limit to expose a quarter-turn.
func TestGetLinearAndAngularSeparation(t *testing.T) {
	worldId := createTestWorld(t)
	staticDef := DefaultBodyDef()
	bodyA := CreateBody(worldId, &staticDef)
	bodyB := CreateBody(worldId, &staticDef)

	def := DefaultRevoluteJointDef()
	def.Base.BodyIdA, def.Base.BodyIdB = bodyA, bodyB
	def.EnableLimit = true
	def.LowerAngle = QZero()
	def.UpperAngle = QZero()
	jointId := CreateRevoluteJoint(worldId, &def)

	separation := QMustParse("0.1")
	bodyB.SetTransform(ToPos(Vec2{X: separation}), MakeRot(QZero()))
	tolerance := QMustParse("0.0001")
	if got := jointId.GetLinearSeparation(); !withinQ(got, separation, tolerance) {
		t.Errorf("linear separation = %v, want %v", got, separation)
	}

	quarterTurn := QMustParse("0.25")
	bodyB.SetTransform(ToPos(Vec2{X: separation}), MakeRot(quarterTurn))
	if got := jointId.GetAngularSeparation(); !withinQ(got, quarterTurn, tolerance) {
		t.Errorf("angular separation = %v, want %v turns", got, quarterTurn)
	}
}
