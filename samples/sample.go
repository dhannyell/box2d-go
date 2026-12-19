// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT
// Ported from samples/sample.h and samples/sample.cpp of Box2D v3.1.1

package samples

import (
	"fmt"
	"math"

	"github.com/dhannyell/box2d-go"
	"github.com/dhannyell/box2d-go/internal/shared"
)

// SampleContext is the shared state a host hands to every sample.
type SampleContext struct {
	Camera   Camera
	Settings Settings
	// Gui is the scene widget set; a headless host uses NopGui.
	Gui Gui
	// Draw is what the world draws into; the host renders it.
	Draw b2.DebugDraw
	// TextLine receives one line of overlay text per call, at the pixel
	// position the reference's DrawString(5, m_textLine, ...) would use. A
	// headless host leaves it nil.
	TextLine func(x, y int, line string)
	// IsKeyDown reports whether a key is currently held. A headless host leaves it nil.
	IsKeyDown func(Key) bool
}

// NewSampleContext returns a context with the reference's startup defaults.
func NewSampleContext() *SampleContext {
	return &SampleContext{
		Camera:   NewCamera(),
		Settings: DefaultSettings(),
		Draw:     b2.DefaultDebugDraw(),
		Gui:      NopGui{},
	}
}

// Sample is one scene. Base supplies the defaults; a scene embeds Base and
// overrides what it needs.
type Sample interface {
	Step()
	UpdateGui()
	Keyboard(key Key)
	MouseDown(p b2.Vec2, button MouseButton, mod Modifier)
	MouseUp(p b2.Vec2, button MouseButton)
	MouseMove(p b2.Vec2)
	Destroy()
}

// Base holds the state every sample shares: the world, the mouse joint and
// the profile.
type Base struct {
	Context         *SampleContext
	WorldId         b2.WorldId
	MouseBodyId     b2.BodyId
	MouseJointId    b2.JointId
	MousePoint      b2.Vec2
	MouseForceScale b2.Q
	StepCount       int
	MaxProfile      b2.Profile
	TotalProfile    b2.Profile

	textLine      int
	textIncrement int
}

// NewBase builds the world and returns the shared state for a new sample.
// Like the reference constructor it reseeds the shared random generator, so
// every scene starts from the same sequence. Worker count does not change the
// resulting bits.
func NewBase(ctx *SampleContext) Base {
	shared.RandomSeed = shared.RandSeed
	b := Base{
		Context:       ctx,
		textLine:      30,
		textIncrement: 22,

		MouseForceScale: b2.F(100),
	}
	b.CreateWorld()
	return b
}

// CreateWorld destroys any live world and creates a fresh one from the
// current settings. It corresponds to Sample::CreateWorld.
func (b *Base) CreateWorld() {
	if !b.WorldId.IsNull() {
		b2.DestroyWorld(b.WorldId)
		b.WorldId = b2.WorldId{}
	}
	worldDef := b2.DefaultWorldDef()
	worldDef.EnableSleep = b.Context.Settings.EnableSleep
	worldDef.WorkerCount = b.Context.Settings.WorkerCount
	b.WorldId = b2.CreateWorld(&worldDef)
}

// Destroy tears the world down. Destroying the world also destroys the
// bomb, the mouse joint and every body created in it.
func (b *Base) Destroy() {
	b2.DestroyWorld(b.WorldId)
}

// DrawTitle draws the scene title on its own reserved line.
func (b *Base) DrawTitle(title string) {
	if b.Context.TextLine != nil {
		b.Context.TextLine(5, 5, title)
	}
	b.textLine = 26
}

// DrawTextLine formats one overlay line and advances the cursor.
func (b *Base) DrawTextLine(format string, args ...any) {
	if b.Context.TextLine != nil {
		b.Context.TextLine(5, b.textLine, fmt.Sprintf(format, args...))
	}
	b.textLine += b.textIncrement
}

// Steps returns the number of steps simulated so far; the host overlay
// reads it through a type assertion, like World.
func (b *Base) Steps() int { return b.StepCount }

// World returns the sample's world id. Sample hides it behind Step and the
// input methods; a host that needs it (memory stats, checksums) type-asserts
// for this method instead of widening the interface.
func (b *Base) World() b2.WorldId { return b.WorldId }

// ResetProfile clears the accumulated profile and the step counter.
func (b *Base) ResetProfile() {
	b.TotalProfile = b2.Profile{}
	b.MaxProfile = b2.Profile{}
	b.StepCount = 0
}

// UpdateGui does nothing by default; a scene overrides it to add controls.
func (b *Base) UpdateGui() {}

// Keyboard does nothing by default; a scene overrides it to react to keys.
func (b *Base) Keyboard(Key) {}

func (b *Base) keyDown(k Key) bool {
	if b.Context.IsKeyDown == nil {
		return false
	}
	return b.Context.IsKeyDown(k)
}

type queryContext struct {
	point  b2.Vec2
	bodyId b2.BodyId
}

// MouseDown starts dragging the first dynamic body under the point, using a
// motor joint anchored to a kinematic mouse body that Step moves to the point.
func (b *Base) MouseDown(p b2.Vec2, button MouseButton, mod Modifier) {
	if !b.MouseJointId.IsNull() {
		return
	}
	if button != MouseButtonLeft {
		return
	}

	d := b2.Vec2{X: b2.QFromRatio(1, 1000), Y: b2.QFromRatio(1, 1000)}
	// A tiny box around the click point, exact at any distance with the click as the origin.
	box := b2.AABB{LowerBound: b2.Vec2{X: d.X.Neg(), Y: d.Y.Neg()}, UpperBound: d}

	qc := queryContext{point: p}
	b.WorldId.OverlapAABB(b2.ToPos(p), box, b2.DefaultQueryFilter(), func(shapeId b2.ShapeId) bool {
		bodyId := shapeId.GetBody()
		if bodyId.GetType() != b2.DynamicBody {
			return true
		}
		if shapeId.TestPoint(b2.ToPos(qc.point)) {
			qc.bodyId = bodyId
			return false
		}
		return true
	})

	if qc.bodyId.IsNull() {
		return
	}

	b.MousePoint = p
	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.KinematicBody
	bodyDef.Position = b2.ToPos(p)
	bodyDef.EnableSleep = false
	b.MouseBodyId = b2.CreateBody(b.WorldId, &bodyDef)

	jointDef := b2.DefaultMotorJointDef()
	jointDef.Base.BodyIdA = b.MouseBodyId
	jointDef.Base.BodyIdB = qc.bodyId
	jointDef.Base.LocalFrameB.P = qc.bodyId.GetLocalPoint(b2.ToPos(p))
	jointDef.LinearHertz = FromFloat64(7.5)
	jointDef.LinearDampingRatio = b2.QOne()

	massData := qc.bodyId.GetMassData()
	g := b.WorldId.GetGravity().Len()
	mg := massData.Mass.Mul(g)
	jointDef.MaxSpringForce = b.MouseForceScale.Mul(mg)
	if massData.Mass.Greater(b2.QZero()) {
		// This acts like angular friction.
		lever := FromFloat64(math.Sqrt(ToFloat64(massData.RotationalInertia.Div(massData.Mass))))
		jointDef.MaxVelocityTorque = FromFloat64(0.25).Mul(lever).Mul(mg)
	}

	b.MouseJointId = b2.CreateMotorJoint(b.WorldId, &jointDef)
}

// MouseUp releases the drag started by MouseDown.
func (b *Base) MouseUp(p b2.Vec2, button MouseButton) {
	if !b.MouseJointId.IsNull() && button == MouseButtonLeft {
		b2.DestroyJoint(b.MouseJointId)
		b.MouseJointId = b2.JointId{}

		b2.DestroyBody(b.MouseBodyId)
		b.MouseBodyId = b2.BodyId{}
	}
}

// MouseMove records the drag target; Step moves the mouse body toward it.
func (b *Base) MouseMove(p b2.Vec2) {
	if !b.MouseJointId.IsValid() {
		// The world or attached body was destroyed.
		b.MouseJointId = b2.JointId{}
	}

	b.MousePoint = p
}

// applyDrawSettings copies the draw toggles of the settings into the debug
// draw, as Step does before it draws the world.
func (b *Base) applyDrawSettings() {
	s := &b.Context.Settings
	draw := &b.Context.Draw
	if s.UseCameraBounds {
		draw.DrawingBounds = b.Context.Camera.GetViewBounds()
	} else {
		draw.DrawingBounds = b2.DefaultDebugDraw().DrawingBounds
	}

	draw.DrawShapes = s.DrawShapes
	draw.DrawJoints = s.DrawJoints
	draw.DrawJointExtras = s.DrawJointExtras
	draw.DrawBounds = s.DrawBounds
	draw.DrawMass = s.DrawMass
	draw.DrawBodyNames = s.DrawBodyNames
	draw.DrawContacts = s.DrawContactPoints
	draw.DrawGraphColors = s.DrawGraphColors
	draw.DrawContactNormals = s.DrawContactNormals
	draw.DrawContactForces = s.DrawContactForces
	draw.DrawContactFeatures = s.DrawContactFeatures
	draw.DrawFrictionForces = s.DrawFrictionForces
	draw.DrawIslands = s.DrawIslands
}

// Step advances the world by one frame, then draws it and records the
// profile. It corresponds to Sample::Step.
func (b *Base) Step() {
	s := &b.Context.Settings
	var timeStep b2.Q
	if s.Hertz > 0 {
		timeStep = b2.QOne().Div(b2.QFromInt(int(s.Hertz)))
	}

	if s.Pause {
		if s.SingleStep {
			s.SingleStep = false
		} else {
			timeStep = b2.QZero()
		}
		b.DrawTextLine("****PAUSED****")
	}

	b.applyDrawSettings()
	draw := &b.Context.Draw

	b.WorldId.EnableSleeping(s.EnableSleep)
	b.WorldId.EnableWarmStarting(s.EnableWarmStarting)
	b.WorldId.EnableContinuous(s.EnableContinuous)
	b.WorldId.SetRestitutionIterations(s.RestitutionIterations)
	b.WorldId.EnableRestitutionPropagation(s.EnableRestitutionPropagation)

	if !b.MouseJointId.IsNull() && !b.MouseJointId.IsValid() {
		// The world or attached body was destroyed.
		b.MouseJointId = b2.JointId{}
		if !b.MouseBodyId.IsNull() {
			b2.DestroyBody(b.MouseBodyId)
			b.MouseBodyId = b2.BodyId{}
		}
	}

	if !b.MouseBodyId.IsNull() && timeStep.Greater(b2.QZero()) {
		b.MouseBodyId.SetTargetTransform(b2.MakeWorldTransform(b2.Transform{P: b.MousePoint, Q: b2.RotIdentity()}), timeStep, true)
	}

	b.WorldId.Step(timeStep, s.SubStepCount)
	b.WorldId.Draw(draw)

	if timeStep.Greater(b2.QZero()) {
		b.StepCount++
	}

	if s.DrawCounters {
		c := b.WorldId.GetCounters()
		b.DrawTextLine("bodies/shapes/contacts/joints = %d/%d/%d/%d", c.BodyCount, c.ShapeCount, c.ContactCount, c.JointCount)
		b.DrawTextLine("islands = %d", c.IslandCount)
		b.DrawTextLine("tree height static/movable = %d/%d", c.StaticTreeHeight, c.TreeHeight)

		total := 0
		colors := "colors: "
		for _, n := range c.ColorCounts {
			colors += fmt.Sprintf("%d/", n)
			total += n
		}
		b.DrawTextLine("%s[%d]", colors, total)
		b.DrawTextLine("stack allocator size = %d K", c.StackUsed/1024)
	}

	p := b.WorldId.GetProfile()
	b.MaxProfile = maxProfile(b.MaxProfile, p)
	b.TotalProfile = addProfile(b.TotalProfile, p)

	if s.DrawProfile {
		var ave b2.Profile
		if b.StepCount > 0 {
			ave = scaleProfile(b.TotalProfile, 1/float64(b.StepCount))
		}
		m := b.MaxProfile
		b.DrawTextLine("step [ave] (max) = %5.2f [%6.2f] (%6.2f) (%d workers)", p.Step, ave.Step, m.Step, s.WorkerCount)
		b.DrawTextLine("pairs [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Pairs, ave.Pairs, m.Pairs)
		b.DrawTextLine("collide [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Collide, ave.Collide, m.Collide)
		b.DrawTextLine("solve [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Solve, ave.Solve, m.Solve)
		b.DrawTextLine("> solver setup [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.SolverSetup, ave.SolverSetup, m.SolverSetup)
		b.DrawTextLine("> constraints [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Constraints, ave.Constraints, m.Constraints)
		b.DrawTextLine(">> prepare constraints [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.PrepareConstraints, ave.PrepareConstraints, m.PrepareConstraints)
		b.DrawTextLine(">> integrate velocities [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.IntegrateVelocities, ave.IntegrateVelocities, m.IntegrateVelocities)
		b.DrawTextLine(">> warm start [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.WarmStart, ave.WarmStart, m.WarmStart)
		b.DrawTextLine(">> solve impulses [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.SolveImpulses, ave.SolveImpulses, m.SolveImpulses)
		b.DrawTextLine(">> integrate positions [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.IntegratePositions, ave.IntegratePositions, m.IntegratePositions)
		b.DrawTextLine(">> relax impulses [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.RelaxImpulses, ave.RelaxImpulses, m.RelaxImpulses)
		b.DrawTextLine(">> restitution [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Restitution, ave.Restitution, m.Restitution)
		b.DrawTextLine(">> store impulses [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.StoreImpulses, ave.StoreImpulses, m.StoreImpulses)
		b.DrawTextLine(">> split islands [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.SplitIslands, ave.SplitIslands, m.SplitIslands)
		b.DrawTextLine("> update transforms [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Transforms, ave.Transforms, m.Transforms)
		b.DrawTextLine("> hit events [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.HitEvents, ave.HitEvents, m.HitEvents)
		b.DrawTextLine("> refit BVH [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Refit, ave.Refit, m.Refit)
		b.DrawTextLine("> sleep islands [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.SleepIslands, ave.SleepIslands, m.SleepIslands)
		b.DrawTextLine("> bullets [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Bullets, ave.Bullets, m.Bullets)
		b.DrawTextLine("sensors [ave] (max) = %5.2f [%6.2f] (%6.2f)", p.Sensors, ave.Sensors, m.Sensors)
	}
}

func maxProfile(a, b b2.Profile) b2.Profile {
	return b2.Profile{
		Step:                max(a.Step, b.Step),
		Pairs:               max(a.Pairs, b.Pairs),
		Collide:             max(a.Collide, b.Collide),
		Solve:               max(a.Solve, b.Solve),
		SolverSetup:         max(a.SolverSetup, b.SolverSetup),
		Constraints:         max(a.Constraints, b.Constraints),
		PrepareConstraints:  max(a.PrepareConstraints, b.PrepareConstraints),
		IntegrateVelocities: max(a.IntegrateVelocities, b.IntegrateVelocities),
		WarmStart:           max(a.WarmStart, b.WarmStart),
		SolveImpulses:       max(a.SolveImpulses, b.SolveImpulses),
		IntegratePositions:  max(a.IntegratePositions, b.IntegratePositions),
		RelaxImpulses:       max(a.RelaxImpulses, b.RelaxImpulses),
		Restitution:         max(a.Restitution, b.Restitution),
		StoreImpulses:       max(a.StoreImpulses, b.StoreImpulses),
		SplitIslands:        max(a.SplitIslands, b.SplitIslands),
		Transforms:          max(a.Transforms, b.Transforms),
		HitEvents:           max(a.HitEvents, b.HitEvents),
		Refit:               max(a.Refit, b.Refit),
		Bullets:             max(a.Bullets, b.Bullets),
		SleepIslands:        max(a.SleepIslands, b.SleepIslands),
		Sensors:             max(a.Sensors, b.Sensors),
	}
}

func addProfile(a, b b2.Profile) b2.Profile {
	return b2.Profile{
		Step:                a.Step + b.Step,
		Pairs:               a.Pairs + b.Pairs,
		Collide:             a.Collide + b.Collide,
		Solve:               a.Solve + b.Solve,
		SolverSetup:         a.SolverSetup + b.SolverSetup,
		Constraints:         a.Constraints + b.Constraints,
		PrepareConstraints:  a.PrepareConstraints + b.PrepareConstraints,
		IntegrateVelocities: a.IntegrateVelocities + b.IntegrateVelocities,
		WarmStart:           a.WarmStart + b.WarmStart,
		SolveImpulses:       a.SolveImpulses + b.SolveImpulses,
		IntegratePositions:  a.IntegratePositions + b.IntegratePositions,
		RelaxImpulses:       a.RelaxImpulses + b.RelaxImpulses,
		Restitution:         a.Restitution + b.Restitution,
		StoreImpulses:       a.StoreImpulses + b.StoreImpulses,
		SplitIslands:        a.SplitIslands + b.SplitIslands,
		Transforms:          a.Transforms + b.Transforms,
		HitEvents:           a.HitEvents + b.HitEvents,
		Refit:               a.Refit + b.Refit,
		Bullets:             a.Bullets + b.Bullets,
		SleepIslands:        a.SleepIslands + b.SleepIslands,
		Sensors:             a.Sensors + b.Sensors,
	}
}

func scaleProfile(a b2.Profile, scale float64) b2.Profile {
	return b2.Profile{
		Step:                scale * a.Step,
		Pairs:               scale * a.Pairs,
		Collide:             scale * a.Collide,
		Solve:               scale * a.Solve,
		SolverSetup:         scale * a.SolverSetup,
		Constraints:         scale * a.Constraints,
		PrepareConstraints:  scale * a.PrepareConstraints,
		IntegrateVelocities: scale * a.IntegrateVelocities,
		WarmStart:           scale * a.WarmStart,
		SolveImpulses:       scale * a.SolveImpulses,
		IntegratePositions:  scale * a.IntegratePositions,
		RelaxImpulses:       scale * a.RelaxImpulses,
		Restitution:         scale * a.Restitution,
		StoreImpulses:       scale * a.StoreImpulses,
		SplitIslands:        scale * a.SplitIslands,
		Transforms:          scale * a.Transforms,
		HitEvents:           scale * a.HitEvents,
		Refit:               scale * a.Refit,
		Bullets:             scale * a.Bullets,
		SleepIslands:        scale * a.SleepIslands,
		Sensors:             scale * a.Sensors,
	}
}

// radiansToTurns converts a reference value in radians, or radians per
// second, to the turns this port uses for angles.
func radiansToTurns(radians float64) b2.Q {
	return FromFloat64(radians / (2 * math.Pi))
}
