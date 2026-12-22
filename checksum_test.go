package b2

import (
	"testing"
)

// TestChecksumIsOrderIndependent pins the commutative fold: two worlds with
// the same bodies, created in opposite orders, share one checksum before and
// after stepping.
func TestChecksumIsOrderIndependent(t *testing.T) {
	positions := []Vec2{v2(0, 10), v2(5, 10), v2(10, 10)}

	build := func(reversed bool) WorldId {
		worldId := createTestWorld(t)
		for i := range positions {
			p := positions[i]
			if reversed {
				p = positions[len(positions)-1-i]
			}
			addDynamicBox(t, worldId, p)
		}
		return worldId
	}

	world1 := build(false)
	world2 := build(true)

	if Checksum(world1) != Checksum(world2) {
		t.Fatalf("checksums differ before stepping: %d and %d", Checksum(world1), Checksum(world2))
	}

	dt := stepDt()
	for range 60 {
		world1.Step(dt, 4)
		world2.Step(dt, 4)
	}
	if Checksum(world1) != Checksum(world2) {
		t.Errorf("checksums differ after stepping: %d and %d", Checksum(world1), Checksum(world2))
	}
}

// TestChecksumSeesContactState checks that adding and updating a contact, and
// then changing a stored impulse, each changes the witness.
func TestChecksumSeesContactState(t *testing.T) {
	worldId := createTestWorld(t)
	idA := addDynamicCircle(t, worldId, v2(0, 0))
	idB := addDynamicCircle(t, worldId, Vec2{X: QMustParse("0.75")})
	w := getWorldFromId(worldId)
	shapeA := firstShape(w, idA)
	shapeB := firstShape(w, idB)

	withoutContact := Checksum(worldId)
	createContact(w, shapeA, shapeB)
	withContact := Checksum(worldId)
	if withContact == withoutContact {
		t.Fatal("adding a contact did not change the checksum")
	}

	c := &w.contacts[0]
	cs := getContactSim(w, c)
	xfA := getBodyTransformQuick(w, getBodyFullId(w, idA))
	xfB := getBodyTransformQuick(w, getBodyFullId(w, idB))
	updateContact(w, cs, shapeA, xfA, Vec2Zero(), shapeB, xfB, Vec2Zero())
	withManifold := Checksum(worldId)
	if withManifold == withContact {
		t.Fatal("updating the contact manifold did not change the checksum")
	}

	cs.manifold.Points[0].NormalImpulse = QOne()
	if Checksum(worldId) == withManifold {
		t.Fatal("a stored contact impulse did not change the checksum")
	}
}

// TestChecksumSeesAStateChange pins sensitivity: a moved body changes the
// checksum, and a sleeping body still contributes its transform.
func TestChecksumSeesAStateChange(t *testing.T) {
	worldId := createTestWorld(t)
	bodyId := addDynamicBox(t, worldId, v2(0, 10))
	before := Checksum(worldId)

	w := getWorldFromId(worldId)
	b := getBodyFullId(w, bodyId)
	getBodyState(w, b).linearVelocity = Vec2{X: QOne()}
	if Checksum(worldId) == before {
		t.Errorf("a velocity change did not change the checksum")
	}
	afterVelocity := Checksum(worldId)

	// A body outside the awake set still contributes its complete body state.
	sleeperDef := DefaultBodyDef()
	sleeperDef.Type = DynamicBody
	sleeperDef.IsAwake = false
	sleeperDef.Position = ToPos(v2(20, 0))
	CreateBody(worldId, &sleeperDef)
	if Checksum(worldId) == afterVelocity {
		t.Errorf("a new sleeping body did not change the checksum")
	}
}

// TestChecksumSeesFutureBehaviour distinguishes worlds that look the same
// now but will integrate differently on the next step.
func TestChecksumSeesFutureBehaviour(t *testing.T) {
	build := func(gravity Vec2, damping Q) WorldId {
		def := DefaultWorldDef()
		def.Gravity = gravity
		worldId := CreateWorld(&def)
		t.Cleanup(func() { DestroyWorld(worldId) })

		bodyDef := DefaultBodyDef()
		bodyDef.Type = DynamicBody
		bodyDef.LinearDamping = damping
		bodyId := CreateBody(worldId, &bodyDef)
		shapeDef := DefaultShapeDef()
		box := MakeSquare(QOne())
		CreatePolygonShape(bodyId, &shapeDef, &box)
		return worldId
	}

	base := build(v2(0, -10), QZero())
	differentGravity := build(v2(0, -9), QZero())
	differentDamping := build(v2(0, -10), QOne())
	if Checksum(base) == Checksum(differentGravity) {
		t.Errorf("world gravity did not change the checksum")
	}
	if Checksum(base) == Checksum(differentDamping) {
		t.Errorf("body damping did not change the checksum")
	}
}

// TestChecksumSeesAPendingSplit pins the island state that the bodies and
// contacts do not show: an island with a removed constraint splits on the
// next step and cannot sleep, so two worlds with the same visible state
// must not share a checksum.
func TestChecksumSeesAPendingSplit(t *testing.T) {
	build := func(chain bool) (WorldId, BodyId) {
		worldId := createTestWorld(t)
		w := getWorldFromId(worldId)
		idA := addDynamicCircle(t, worldId, v2(0, 0))
		idB := addDynamicCircle(t, worldId, v2(1, 0))
		idC := addDynamicCircle(t, worldId, v2(2, 0))
		startTouching(t, w, idA, idB)
		if chain {
			c := startTouching(t, w, idB, idC)
			destroyContact(w, c, false)
		}
		return worldId, idA
	}

	pending, idA := build(true)
	settled, _ := build(false)
	w := getWorldFromId(pending)
	if w.islands[getBodyFullId(w, idA).islandId].constraintRemoveCount == 0 {
		t.Fatalf("the chain world has no pending split")
	}
	if Checksum(pending) == Checksum(settled) {
		t.Errorf("a pending island split did not change the checksum")
	}
}

func buildChecksumWitness(t *testing.T, worldId WorldId) {
	t.Helper()
	var bodies [5]BodyId
	for i := range 5 {
		position := v2(i*3, i)
		if i == 1 {
			position = v2(1, 0)
		}
		id := addDynamicBox(t, worldId, position)
		bodies[i] = id
		w := getWorldFromId(worldId)
		b := getBodyFullId(w, id)
		getBodyState(w, b).angularVelocity = QMustParse("0.1")
	}
}

// TestChecksumMatchesDeterministicWitness pins one value across processes and
// architectures. Every CI target must produce the same integer.
func TestChecksumMatchesDeterministicWitness(t *testing.T) {
	worldId := createTestWorld(t)
	buildChecksumWitness(t, worldId)

	// Only the boxes 0 and 1 overlap, and the broadphase pairs them on the
	// first step.
	dt := stepDt()
	for range 120 {
		worldId.Step(dt, 4)
	}

	if got := Checksum(worldId); got != checksumWitness {
		t.Errorf("checksum = %d, want %d", got, checksumWitness)
	}
}

func buildSplitStacks(worldId WorldId) BodyId {
	half := QHalf()
	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: half.Neg()})
	groundId := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	ground := MakeBox(QFromInt(4), half)
	CreatePolygonShape(groundId, &shapeDef, &ground)

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	box := MakeSquare(half)
	x := QFromRatio(3, 4)
	for i := range 3 {
		bodyDef.Position = ToPos(Vec2{X: x.Neg(), Y: QFromInt(i).Add(half)})
		bodyId := CreateBody(worldId, &bodyDef)
		CreatePolygonShape(bodyId, &shapeDef, &box)

		bodyDef.Position = ToPos(Vec2{X: x, Y: posY(bodyDef.Position)})
		bodyId = CreateBody(worldId, &bodyDef)
		CreatePolygonShape(bodyId, &shapeDef, &box)
	}

	bodyDef.Position = ToPos(Vec2{Y: QFromRatio(13, 4)})
	connectorId := CreateBody(worldId, &bodyDef)
	connector := MakeBox(QFromRatio(3, 2), QFromRatio(1, 4))
	CreatePolygonShape(connectorId, &shapeDef, &connector)
	return connectorId
}

func TestStepIsWorkerCountIndependent(t *testing.T) {
	stepInParallel(t)
	type scene struct {
		name        string
		enableSleep bool
		build       func(*testing.T, WorldId) BodyId
		destroyStep int
		expectSplit bool
	}

	scenes := []scene{
		{name: "witness", enableSleep: true, build: func(t *testing.T, worldId WorldId) BodyId {
			buildChecksumWitness(t, worldId)
			return BodyId{}
		}},
		{name: "pyramid", enableSleep: false, build: func(_ *testing.T, worldId WorldId) BodyId {
			buildPyramid(worldId, 20)
			return BodyId{}
		}},
		{name: "bullets", enableSleep: true, build: func(_ *testing.T, worldId WorldId) BodyId {
			// 256 bodies span several blocks of the body finalize.
			buildBulletRange(worldId, 256)
			return BodyId{}
		}},
		{name: "revolute chain", enableSleep: true, build: func(_ *testing.T, worldId WorldId) BodyId {
			buildRevoluteChain(worldId)
			return BodyId{}
		}},
		{name: "sensors", enableSleep: false, build: func(_ *testing.T, worldId WorldId) BodyId {
			buildPyramidWithSensors(worldId, 10, 40)
			return BodyId{}
		}},
		{name: "split stacks", enableSleep: true, destroyStep: 30, expectSplit: true, build: func(_ *testing.T, worldId WorldId) BodyId {
			return buildSplitStacks(worldId)
		}},
	}

	run := func(scene scene, workerCount int) [4]uint64 {
		def := DefaultWorldDef()
		def.WorkerCount = workerCount
		def.EnableSleep = scene.enableSleep
		worldId := CreateWorld(&def)
		if worldId.IsNull() {
			t.Fatalf("scene %s workers=%d: CreateWorld returned the null id", scene.name, workerCount)
		}
		defer DestroyWorld(worldId)
		destroyId := scene.build(t, worldId)

		var checksums [4]uint64
		splitCount := 0
		dt := QFromRatio(1, 60)
		for step := 1; step <= 120; step++ {
			if step == scene.destroyStep {
				DestroyBody(destroyId)
			}
			w := getWorldFromId(worldId)
			beforeSplit := w.splitIslandId
			beforeIslands := w.islandIdPool.IdCount()
			worldId.Step(dt, 4)
			if beforeSplit != nullIndex && w.splitIslandId == nullIndex && beforeIslands < w.islandIdPool.IdCount() {
				splitCount++
			}
			if step%30 == 0 {
				checksums[step/30-1] = Checksum(worldId)
			}
		}
		if scene.expectSplit && splitCount == 0 {
			t.Fatalf("scene %s workers=%d did not split an island", scene.name, workerCount)
		}
		return checksums
	}

	for _, scene := range scenes {
		want := run(scene, 1)
		for _, workerCount := range []int{2, 3, 4, 7} {
			got := run(scene, workerCount)
			for i := range got {
				if got[i] != want[i] {
					t.Fatalf("scene %s workers=%d diverged at step %d: checksum = %d, want %d", scene.name, workerCount, 30*(i+1), got[i], want[i])
				}
			}
		}
	}
}

// TestChecksumIgnoresTheTreeTopology pins the pair order: a pyramid whose
// trees are rebuilt from scratch before the first step yields the checksum
// of the pyramid whose trees grew by insertion, because the update sorts
// the new pairs by shape id.
func TestChecksumIgnoresTheTreeTopology(t *testing.T) {
	run := func(rebuild bool) uint64 {
		worldId := createTestWorld(t)
		w := getWorldFromId(worldId)
		buildPyramid(worldId, 6)
		if rebuild {
			for i := range BodyTypeCount {
				// The rebuild clears the moved flags, which the first
				// update still needs.
				tree := &w.broadPhase.trees[i]
				moved := tree.gatherMovedProxies(nil)
				tree.rebuild(true)
				for _, proxyId := range moved {
					tree.markProxyMovedSerial(proxyId)
				}
				tree.validate()
			}
		}
		dt := stepDt()
		for range 60 {
			worldId.Step(dt, 4)
		}
		validateWorld(w)
		return Checksum(worldId)
	}

	grown := run(false)
	rebuilt := run(true)
	if grown != rebuilt {
		t.Errorf("the rebuilt trees give %d, the grown trees %d", rebuilt, grown)
	}
}
