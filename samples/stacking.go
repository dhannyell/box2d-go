// SPDX-FileCopyrightText: 2022 Erin Catto
// SPDX-License-Identifier: MIT
// Ported from samples/sample_stacking.cpp of Box2D v3.2.0

package samples

import (
	"github.com/dhannyell/box2d-go"
	"github.com/dhannyell/box2d-go/internal/shared"
)

func init() {
	RegisterSample("Stacking", "Single Box", NewSingleBox)
	RegisterSample("Stacking", "Tilted Stack", NewTiltedStack)
	RegisterSample("Stacking", "Vertical Stack", NewVerticalStack)
	RegisterSample("Stacking", "Circle Stack", NewCircleStack)
	RegisterSample("Stacking", "Capsule Stack", NewCapsuleStack)
	RegisterSample("Stacking", "Cliff", NewCliff)
	RegisterSample("Stacking", "Arch", NewArch)
	RegisterSample("Stacking", "Double Domino", NewDoubleDomino)
	RegisterSample("Stacking", "Confined", NewConfined)
	RegisterSample("Stacking", "Card House", NewCardHouse)
}

// SingleBox drops a box with sideways velocity onto a long ground segment.
type SingleBox struct {
	Base
	bodyId b2.BodyId
}

// NewSingleBox builds the scene, matching the reference SingleBox
// constructor.
func NewSingleBox(ctx *SampleContext) Sample {
	s := &SingleBox{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0, Y: 2.5}
		ctx.Camera.Zoom = 3.5
	}

	extent := b2.QOne()

	bodyDef := b2.DefaultBodyDef()
	groundId := b2.CreateBody(s.WorldId, &bodyDef)

	groundWidth := b2.F(66).Mul(extent)
	shapeDef := b2.DefaultShapeDef()

	segment := b2.Segment{
		Point1: b2.Vec2{X: groundWidth.Neg(), Y: b2.QZero()},
		Point2: b2.Vec2{X: groundWidth, Y: b2.QZero()},
	}
	b2.CreateSegmentShape(groundId, &shapeDef, &segment)

	bodyDef.Type = b2.DynamicBody
	box := b2.MakeBox(extent, extent)
	bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.QZero(), Y: b2.QOne()})
	bodyDef.LinearVelocity = b2.Vec2{X: b2.F(5), Y: b2.QZero()}
	s.bodyId = b2.CreateBody(s.WorldId, &bodyDef)
	b2.CreatePolygonShape(s.bodyId, &shapeDef, &box)

	return s
}

// Step advances the scene and reports the box position.
func (s *SingleBox) Step() {
	s.Base.Step()

	position := s.bodyId.GetPosition()
	s.DrawTextLine("(x, y) = (%.2g, %.2g)", ToFloat64(b2.ToVec2(position).X), ToFloat64(b2.ToVec2(position).Y))
}

// TiltedStack creates ten columns of ten rounded boxes with a small offset.
type TiltedStack struct {
	Base
	bodies [tiltedStackRows * tiltedStackColumns]b2.BodyId
}

const (
	tiltedStackColumns = 10
	tiltedStackRows    = 10
)

// NewTiltedStack builds the tilted stack scene.
func NewTiltedStack(ctx *SampleContext) Sample {
	s := &TiltedStack{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 7.5, Y: 7.5}
		ctx.Camera.Zoom = 20.0
	}

	{
		bodyDef := b2.DefaultBodyDef()
		bodyDef.Position = b2.ToPos(b2.V2(0, -1))
		groundID := b2.CreateBody(s.WorldId, &bodyDef)

		box := b2.MakeBox(b2.F(1000), b2.QOne())
		shapeDef := b2.DefaultShapeDef()
		b2.CreatePolygonShape(groundID, &shapeDef, &box)
	}

	for i := range s.bodies {
		s.bodies[i] = b2.BodyId{}
	}

	box := b2.MakeRoundedBox(b2.F(0.45), b2.F(0.45), b2.F(0.05))
	shapeDef := b2.DefaultShapeDef()
	shapeDef.Density = b2.QOne()
	shapeDef.Material.Friction = b2.F(0.3)

	offset := b2.F(0.2)
	dx := b2.F(5)
	xroot := dx.Mul(b2.QFromRatio(-1*(tiltedStackColumns-1), 2))

	for j := range tiltedStackColumns {
		x := xroot.Add(dx.Mul(b2.F(j)))

		for i := range tiltedStackRows {
			bodyDef := b2.DefaultBodyDef()
			bodyDef.Type = b2.DynamicBody

			n := j*tiltedStackRows + i
			bodyDef.Position = b2.ToPos(b2.Vec2{
				X: x.Add(offset.Mul(b2.F(i))),
				Y: b2.QFromRatio(1, 2).Add(b2.F(i)),
			})
			bodyID := b2.CreateBody(s.WorldId, &bodyDef)

			s.bodies[n] = bodyID
			b2.CreatePolygonShape(bodyID, &shapeDef, &box)
		}
	}

	return s
}

const (
	verticalStackMaxColumns = 10
	verticalStackMaxRows    = 160
	verticalStackMaxBullets = 8
)

// VerticalStack demonstrates continuous collision with configurable stacks
// and fast bullets.
type VerticalStack struct {
	Base
	bullets [verticalStackMaxBullets]b2.BodyId
	bodies  [verticalStackMaxRows * verticalStackMaxColumns]b2.BodyId

	columnCount int
	rowCount    int
	bulletCount int
	shapeType   int
	bulletType  int
}

const (
	verticalStackCircleShape = iota
	verticalStackBoxShape
)

// NewVerticalStack builds the configurable vertical stack scene.
func NewVerticalStack(ctx *SampleContext) Sample {
	s := &VerticalStack{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: -7.0, Y: 9.0}
		ctx.Camera.Zoom = 14.0
	}

	{
		bodyDef := b2.DefaultBodyDef()
		groundID := b2.CreateBody(s.WorldId, &bodyDef)
		shapeDef := b2.DefaultShapeDef()

		segment := b2.Segment{
			Point1: b2.V2(10, 0),
			Point2: b2.V2(10, 80),
		}
		b2.CreateSegmentShape(groundID, &shapeDef, &segment)

		segment = b2.Segment{
			Point1: b2.V2(-100, 0),
			Point2: b2.V2(100, 0),
		}
		b2.CreateSegmentShape(groundID, &shapeDef, &segment)
	}

	for i := range s.bodies {
		s.bodies[i] = b2.BodyId{}
	}
	for i := range s.bullets {
		s.bullets[i] = b2.BodyId{}
	}

	s.shapeType = verticalStackBoxShape
	s.rowCount = 12
	s.columnCount = 1
	s.bulletCount = 1
	s.bulletType = verticalStackCircleShape

	s.createStacks()
	return s
}

func (s *VerticalStack) createStacks() {
	for i := range s.bodies {
		if !s.bodies[i].IsNull() {
			b2.DestroyBody(s.bodies[i])
			s.bodies[i] = b2.BodyId{}
		}
	}

	circle := b2.Circle{Radius: b2.QHalf()}
	box := b2.MakeRoundedBox(b2.F(0.45), b2.F(0.45), b2.F(0.05))
	shapeDef := b2.DefaultShapeDef()
	shapeDef.Density = b2.QOne()
	shapeDef.Material.Friction = b2.F(0.3)

	offset := b2.QFromRatio(1, 100)
	if s.shapeType == verticalStackCircleShape {
		offset = b2.QZero()
	}

	dx := b2.F(-3)
	xroot := b2.F(8)

	for j := range s.columnCount {
		x := xroot.Add(dx.Mul(b2.F(j)))

		for i := range s.rowCount {
			bodyDef := b2.DefaultBodyDef()
			bodyDef.Type = b2.DynamicBody

			n := j*s.rowCount + i
			shift := offset
			if i%2 == 0 {
				shift = offset.Neg()
			}
			bodyDef.Position = b2.ToPos(b2.Vec2{
				X: x.Add(shift),
				Y: b2.QFromRatio(1, 2).Add(b2.F(i)),
			})
			bodyID := b2.CreateBody(s.WorldId, &bodyDef)

			s.bodies[n] = bodyID
			if s.shapeType == verticalStackCircleShape {
				b2.CreateCircleShape(bodyID, &shapeDef, &circle)
			} else {
				b2.CreatePolygonShape(bodyID, &shapeDef, &box)
			}
		}
	}
}

func (s *VerticalStack) destroyBody() {
	for j := range s.columnCount {
		for i := range s.rowCount {
			n := j*s.rowCount + i
			if !s.bodies[n].IsNull() {
				b2.DestroyBody(s.bodies[n])
				s.bodies[n] = b2.BodyId{}
				break
			}
		}
	}
}

func (s *VerticalStack) destroyBullets() {
	for i := range s.bullets {
		if !s.bullets[i].IsNull() {
			b2.DestroyBody(s.bullets[i])
			s.bullets[i] = b2.BodyId{}
		}
	}
}

func (s *VerticalStack) fireBullets() {
	circle := b2.Circle{Radius: b2.QFromRatio(1, 4)}
	box := b2.MakeBox(b2.QFromRatio(1, 4), b2.QFromRatio(1, 4))
	shapeDef := b2.DefaultShapeDef()
	shapeDef.Density = b2.F(4)

	for i := range s.bulletCount {
		bodyDef := b2.DefaultBodyDef()
		bodyDef.Type = b2.DynamicBody
		bodyDef.Position = b2.ToPos(b2.Vec2{
			X: b2.F(-26.7).Sub(b2.F(i)),
			Y: b2.F(6),
		})
		// Bullet speed is linear velocity, so it is not converted to turns.
		speed := shared.RandomFloatRange(b2.F(200), b2.F(300))
		bodyDef.LinearVelocity = b2.Vec2{X: speed}
		bodyDef.IsBullet = true

		bulletID := b2.CreateBody(s.WorldId, &bodyDef)
		if s.bulletType == verticalStackBoxShape {
			b2.CreatePolygonShape(bulletID, &shapeDef, &box)
		} else {
			b2.CreateCircleShape(bulletID, &shapeDef, &circle)
		}
		s.bullets[i] = bulletID
	}
}

// Keyboard fires the bullets on B, as the reference does.
func (s *VerticalStack) Keyboard(key Key) {
	if key == KeyB {
		s.destroyBullets()
		s.fireBullets()
		return
	}
	s.Base.Keyboard(key)
}

// UpdateGui exposes the stack and bullet controls in reference order.
func (s *VerticalStack) UpdateGui() {
	height := 230
	gui := s.Context.Gui
	gui.Begin("Vertical Stack", 10, s.Context.Camera.Height-height-50, 240, height)

	changed := false
	shapeTypes := []string{"Circle", "Box"}
	changed = changed || gui.Combo("Shape", &s.shapeType, shapeTypes)
	changed = changed || gui.SliderInt("Rows", &s.rowCount, 1, verticalStackMaxRows)
	changed = changed || gui.SliderInt("Columns", &s.columnCount, 1, verticalStackMaxColumns)
	gui.SliderInt("Bullets", &s.bulletCount, 1, verticalStackMaxBullets)
	gui.Combo("Bullet Shape", &s.bulletType, shapeTypes)

	if gui.Button("Fire Bullets") {
		s.destroyBullets()
		s.fireBullets()
	}

	if gui.Button("Destroy Body") {
		s.destroyBody()
	}

	changed = changed || gui.Button("Reset Stack")
	if changed {
		s.destroyBullets()
		s.createStacks()
	}

	gui.End()
}

// CircleStack collects hit points and displays the shape indices involved.
type CircleStack struct {
	Base
	events []circleStackEvent
}

type circleStackEvent struct {
	indexA int
	indexB int
}

// NewCircleStack builds the hit-event circle stack.
func NewCircleStack(ctx *SampleContext) Sample {
	s := &CircleStack{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0.0, Y: 5.0}
		ctx.Camera.Zoom = 6.0
	}

	shapeIndex := 0
	{
		bodyDef := b2.DefaultBodyDef()
		groundID := b2.CreateBody(s.WorldId, &bodyDef)
		shapeDef := b2.DefaultShapeDef()
		shapeDef.UserData = shapeIndex
		shapeIndex++

		segment := b2.Segment{
			Point1: b2.V2(-10, 0),
			Point2: b2.V2(10, 0),
		}
		b2.CreateSegmentShape(groundID, &shapeDef, &segment)
	}

	s.WorldId.SetGravity(b2.V2(0, -20))
	s.WorldId.SetContactTuning(b2.F(90), b2.F(10), b2.F(3))

	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.DynamicBody
	circle := b2.Circle{Radius: b2.QHalf()}
	shapeDef := b2.DefaultShapeDef()
	shapeDef.EnableHitEvents = true
	shapeDef.Material.Friction = b2.QZero()
	shapeDef.Material.Restitution = b2.F(0.8)

	y := b2.QFromRatio(3, 4)
	for i := range 4 {
		setPosY(&bodyDef.Position, y)
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		shapeDef.UserData = shapeIndex
		shapeDef.Density = b2.F(1 + 4*i)
		shapeIndex++
		b2.CreateCircleShape(bodyID, &shapeDef, &circle)
		y = y.Add(b2.QFromRatio(5, 4))
	}

	return s
}

func (s *CircleStack) Step() {
	s.Base.Step()

	events := s.WorldId.GetContactEvents()
	for _, event := range events.HitEvents {
		indexA, _ := event.ShapeIdA.GetUserData().(int)
		indexB, _ := event.ShapeIdB.GetUserData().(int)
		s.Context.Draw.DrawPointFcn(event.Point, b2.F(10), b2.ColorWhite)
		s.events = append(s.events, circleStackEvent{indexA: indexA, indexB: indexB})
	}

	for _, event := range s.events {
		s.DrawTextLine("%d, %d", event.indexA, event.indexB)
	}
}

// CapsuleStack drops twenty capsules onto a wide ground box.
type CapsuleStack struct {
	Base
}

// NewCapsuleStack builds the capsule stack scene.
func NewCapsuleStack(ctx *SampleContext) Sample {
	s := &CapsuleStack{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0.0, Y: 5.0}
		ctx.Camera.Zoom = 6.0
	}

	{
		bodyDef := b2.DefaultBodyDef()
		bodyDef.Position = b2.ToPos(b2.V2(0, -1))
		groundID := b2.CreateBody(s.WorldId, &bodyDef)

		shapeDef := b2.DefaultShapeDef()
		polygon := b2.MakeBox(b2.F(10), b2.QOne())
		b2.CreatePolygonShape(groundID, &shapeDef, &polygon)
	}

	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.DynamicBody
	a := b2.QFromRatio(1, 4)
	capsule := b2.Capsule{
		Center1: b2.Vec2{X: b2.F(-4).Mul(a)},
		Center2: b2.Vec2{X: b2.F(4).Mul(a)},
		Radius:  a,
	}
	shapeDef := b2.DefaultShapeDef()

	y := b2.F(2).Mul(a)
	for range 20 {
		setPosY(&bodyDef.Position, y)
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCapsuleShape(bodyID, &shapeDef, &capsule)
		y = y.Add(b2.F(3).Mul(a))
	}

	return s
}

// Cliff runs moving shapes across a stepped set of static surfaces.
type Cliff struct {
	Base
	bodyIDs [9]b2.BodyId
	flip    bool
}

// NewCliff builds the cliff scene.
func NewCliff(ctx *SampleContext) Sample {
	s := &Cliff{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Zoom = 25.0 * 0.5
		ctx.Camera.Center = Vec2f{X: 0.0, Y: 5.0}
	}

	{
		bodyDef := b2.DefaultBodyDef()
		groundID := b2.CreateBody(s.WorldId, &bodyDef)
		shapeDef := b2.DefaultShapeDef()
		box := b2.MakeOffsetBox(b2.F(100), b2.QOne(), b2.V2(0, -1), b2.RotIdentity())
		b2.CreatePolygonShape(groundID, &shapeDef, &box)

		segment := b2.Segment{
			Point1: b2.V2(-14, 4),
			Point2: b2.V2(-8, 4),
		}
		b2.CreateSegmentShape(groundID, &shapeDef, &segment)

		box = b2.MakeOffsetBox(b2.F(3), b2.QFromRatio(1, 2), b2.V2(0, 4), b2.RotIdentity())
		b2.CreatePolygonShape(groundID, &shapeDef, &box)

		capsule := b2.Capsule{
			Center1: b2.V2(8.5, 4.0),
			Center2: b2.V2(13.5, 4.0),
			Radius:  b2.QHalf(),
		}
		b2.CreateCapsuleShape(groundID, &shapeDef, &capsule)
	}

	s.flip = false
	for i := range s.bodyIDs {
		s.bodyIDs[i] = b2.BodyId{}
	}
	s.createBodies()

	return s
}

func (s *Cliff) createBodies() {
	for i := range s.bodyIDs {
		if !s.bodyIDs[i].IsNull() {
			b2.DestroyBody(s.bodyIDs[i])
			s.bodyIDs[i] = b2.BodyId{}
		}
	}

	sign := b2.QOne()
	if s.flip {
		sign = sign.Neg()
	}

	capsule := b2.Capsule{
		Center1: b2.Vec2{X: b2.QFromRatio(-1, 4)},
		Center2: b2.Vec2{X: b2.QFromRatio(1, 4)},
		Radius:  b2.QFromRatio(1, 4),
	}
	circle := b2.Circle{Radius: b2.QHalf()}
	square := b2.MakeSquare(b2.QHalf())

	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.DynamicBody

	{
		shapeDef := b2.DefaultShapeDef()
		shapeDef.Material.Friction = b2.QFromRatio(1, 100)
		bodyDef.LinearVelocity = b2.Vec2{X: b2.F(2).Mul(sign)}

		offset := b2.QZero()
		if s.flip {
			offset = b2.F(-4)
		}

		bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.F(-9).Add(offset), Y: b2.F(4.25)})
		s.bodyIDs[0] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCapsuleShape(s.bodyIDs[0], &shapeDef, &capsule)

		bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.F(2).Add(offset), Y: b2.F(4.75)})
		s.bodyIDs[1] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCapsuleShape(s.bodyIDs[1], &shapeDef, &capsule)

		bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.F(13).Add(offset), Y: b2.F(4.75)})
		s.bodyIDs[2] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCapsuleShape(s.bodyIDs[2], &shapeDef, &capsule)
	}

	{
		shapeDef := b2.DefaultShapeDef()
		shapeDef.Material.Friction = b2.QFromRatio(1, 100)
		bodyDef.LinearVelocity = b2.Vec2{X: b2.F(2.5).Mul(sign)}

		bodyDef.Position = b2.ToPos(b2.V2(-11.0, 4.5))
		s.bodyIDs[3] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreatePolygonShape(s.bodyIDs[3], &shapeDef, &square)

		bodyDef.Position = b2.ToPos(b2.V2(0, 5))
		s.bodyIDs[4] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreatePolygonShape(s.bodyIDs[4], &shapeDef, &square)

		bodyDef.Position = b2.ToPos(b2.V2(11, 5))
		s.bodyIDs[5] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreatePolygonShape(s.bodyIDs[5], &shapeDef, &square)
	}

	{
		shapeDef := b2.DefaultShapeDef()
		shapeDef.Material.Friction = b2.QFromRatio(1, 5)
		bodyDef.LinearVelocity = b2.Vec2{X: b2.F(1.5).Mul(sign)}

		offset := b2.QZero()
		if s.flip {
			offset = b2.F(4)
		}

		bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.F(-13).Add(offset), Y: b2.F(4.5)})
		s.bodyIDs[6] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCircleShape(s.bodyIDs[6], &shapeDef, &circle)

		bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.F(-2).Add(offset), Y: b2.F(5)})
		s.bodyIDs[7] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCircleShape(s.bodyIDs[7], &shapeDef, &circle)

		bodyDef.Position = b2.ToPos(b2.Vec2{X: b2.F(9).Add(offset), Y: b2.F(5)})
		s.bodyIDs[8] = b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreateCircleShape(s.bodyIDs[8], &shapeDef, &circle)
	}
}

// UpdateGui provides the reference Flip control.
func (s *Cliff) UpdateGui() {
	height := 60
	gui := s.Context.Gui
	gui.Begin("Cliff", 10, s.Context.Camera.Height-height-50, 160, height)
	if gui.Button("Flip") {
		s.flip = !s.flip
		s.createBodies()
	}
	gui.End()
}

// Arch builds two symmetric polygon arches with a keystone and four boxes.
type Arch struct {
	Base
}

// NewArch builds the arch scene from the reference vertex tables.
func NewArch(ctx *SampleContext) Sample {
	s := &Arch{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0.0, Y: 8.0}
		ctx.Camera.Zoom = 25.0 * 0.35
	}

	ps1 := [9]b2.Vec2{
		{X: b2.F(16.0), Y: b2.F(0.0)},
		{X: b2.F(14.93803712795643), Y: b2.F(5.133601056842984)},
		{X: b2.F(13.79871746027416), Y: b2.F(10.24928069555078)},
		{X: b2.F(12.56252963284711), Y: b2.F(15.34107019122473)},
		{X: b2.F(11.20040987372525), Y: b2.F(20.39856541571217)},
		{X: b2.F(9.66521217819836), Y: b2.F(25.40369899225096)},
		{X: b2.F(7.87179930638133), Y: b2.F(30.3179337000085)},
		{X: b2.F(5.635199558196225), Y: b2.F(35.03820717801641)},
		{X: b2.F(2.405937953536585), Y: b2.F(39.09554102558315)},
	}
	ps2 := [9]b2.Vec2{
		{X: b2.F(24.0), Y: b2.F(0.0)},
		{X: b2.F(22.33619528222415), Y: b2.F(6.02299846205841)},
		{X: b2.F(20.54936888969905), Y: b2.F(12.00964361211476)},
		{X: b2.F(18.60854610798073), Y: b2.F(17.9470321677465)},
		{X: b2.F(16.46769273811807), Y: b2.F(23.81367936585418)},
		{X: b2.F(14.05325025774858), Y: b2.F(29.57079353071012)},
		{X: b2.F(11.23551045834022), Y: b2.F(35.13775818285372)},
		{X: b2.F(7.752568160730571), Y: b2.F(40.30450679009583)},
		{X: b2.F(3.016931552701656), Y: b2.F(44.28891593799322)},
	}

	scale := b2.QFromRatio(1, 4)
	for i := range ps1 {
		ps1[i].X = ps1[i].X.Mul(scale)
		ps1[i].Y = ps1[i].Y.Mul(scale)
		ps2[i].X = ps2[i].X.Mul(scale)
		ps2[i].Y = ps2[i].Y.Mul(scale)
	}

	shapeDef := b2.DefaultShapeDef()
	shapeDef.Material.Friction = b2.F(0.6)

	{
		bodyDef := b2.DefaultBodyDef()
		groundID := b2.CreateBody(s.WorldId, &bodyDef)
		segment := b2.Segment{
			Point1: b2.V2(-100, 0),
			Point2: b2.V2(100, 0),
		}
		b2.CreateSegmentShape(groundID, &shapeDef, &segment)
	}

	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.DynamicBody
	for i := range 8 {
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		points := []b2.Vec2{ps1[i], ps2[i], ps2[i+1], ps1[i+1]}
		hull := b2.ComputeHull(points)
		polygon := b2.MakePolygon(&hull, b2.QZero())
		b2.CreatePolygonShape(bodyID, &shapeDef, &polygon)
	}

	for i := range 8 {
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		points := []b2.Vec2{
			{X: ps2[i].X.Neg(), Y: ps2[i].Y},
			{X: ps1[i].X.Neg(), Y: ps1[i].Y},
			{X: ps1[i+1].X.Neg(), Y: ps1[i+1].Y},
			{X: ps2[i+1].X.Neg(), Y: ps2[i+1].Y},
		}
		hull := b2.ComputeHull(points)
		polygon := b2.MakePolygon(&hull, b2.QZero())
		b2.CreatePolygonShape(bodyID, &shapeDef, &polygon)
	}

	{
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		points := []b2.Vec2{
			ps1[8], ps2[8],
			{X: ps2[8].X.Neg(), Y: ps2[8].Y},
			{X: ps1[8].X.Neg(), Y: ps1[8].Y},
		}
		hull := b2.ComputeHull(points)
		polygon := b2.MakePolygon(&hull, b2.QZero())
		b2.CreatePolygonShape(bodyID, &shapeDef, &polygon)
	}

	box := b2.MakeBox(b2.F(2), b2.QHalf())
	for i := range 4 {
		bodyDef.Position = b2.ToPos(b2.Vec2{
			Y: b2.QHalf().Add(ps2[8].Y).Add(b2.F(i)),
		})
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreatePolygonShape(bodyID, &shapeDef, &box)
	}

	return s
}

// DoubleDomino builds a row of dominoes and nudges the first one.
type DoubleDomino struct {
	Base
}

// NewDoubleDomino builds the double domino scene.
func NewDoubleDomino(ctx *SampleContext) Sample {
	s := &DoubleDomino{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0.0, Y: 4.0}
		ctx.Camera.Zoom = 25.0 * 0.25
	}

	{
		bodyDef := b2.DefaultBodyDef()
		bodyDef.Position = b2.ToPos(b2.V2(0, -1))
		groundID := b2.CreateBody(s.WorldId, &bodyDef)
		box := b2.MakeBox(b2.F(100), b2.F(1))
		shapeDef := b2.DefaultShapeDef()
		b2.CreatePolygonShape(groundID, &shapeDef, &box)
	}

	box := b2.MakeBox(b2.QFromRatio(1, 8), b2.QHalf())
	shapeDef := b2.DefaultShapeDef()
	shapeDef.Material.Friction = b2.F(0.6)
	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.DynamicBody
	count := 15
	x := b2.QFromRatio(-count, 2)
	for i := range count {
		bodyDef.Position = b2.ToPos(b2.Vec2{X: x, Y: b2.QHalf()})
		bodyID := b2.CreateBody(s.WorldId, &bodyDef)
		b2.CreatePolygonShape(bodyID, &shapeDef, &box)
		if i == 0 {
			bodyID.ApplyLinearImpulse(
				b2.V2(0.2, 0.0),
				b2.ToPos(b2.Vec2{X: x, Y: b2.F(1)}),
				true,
			)
		}
		x = x.Add(b2.QOne())
	}

	return s
}

const (
	confinedGridCount = 25
	confinedMaxCount  = confinedGridCount * confinedGridCount
)

// Confined fills a capsule-framed box with zero-gravity circles.
type Confined struct {
	Base
	row    int
	column int
	count  int
}

// NewConfined builds the confined circle grid.
func NewConfined(ctx *SampleContext) Sample {
	s := &Confined{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0.0, Y: 10.0}
		ctx.Camera.Zoom = 25.0 * 0.5
	}

	{
		bodyDef := b2.DefaultBodyDef()
		groundID := b2.CreateBody(s.WorldId, &bodyDef)
		shapeDef := b2.DefaultShapeDef()
		capsule := b2.Capsule{
			Center1: b2.V2(-10.5, 0.0),
			Center2: b2.V2(10.5, 0.0),
			Radius:  b2.QHalf(),
		}
		b2.CreateCapsuleShape(groundID, &shapeDef, &capsule)
		capsule = b2.Capsule{
			Center1: b2.V2(-10.5, 0.0),
			Center2: b2.V2(-10.5, 20.5),
			Radius:  b2.QHalf(),
		}
		b2.CreateCapsuleShape(groundID, &shapeDef, &capsule)
		capsule = b2.Capsule{
			Center1: b2.V2(10.5, 0.0),
			Center2: b2.V2(10.5, 20.5),
			Radius:  b2.QHalf(),
		}
		b2.CreateCapsuleShape(groundID, &shapeDef, &capsule)
		capsule = b2.Capsule{
			Center1: b2.V2(-10.5, 20.5),
			Center2: b2.V2(10.5, 20.5),
			Radius:  b2.QHalf(),
		}
		b2.CreateCapsuleShape(groundID, &shapeDef, &capsule)
	}

	s.row = 0
	s.column = 0
	s.count = 0
	bodyDef := b2.DefaultBodyDef()
	bodyDef.Type = b2.DynamicBody
	bodyDef.GravityScale = b2.QZero()
	shapeDef := b2.DefaultShapeDef()
	circle := b2.Circle{Radius: b2.QHalf()}
	step := b2.QFromRatio(18, confinedGridCount)
	for s.count < confinedMaxCount {
		s.row = 0
		for range confinedGridCount {
			x := b2.F(-8.75).Add(b2.F(s.column).Mul(step))
			y := b2.F(1.5).Add(b2.F(s.row).Mul(step))
			bodyDef.Position = b2.ToPos(b2.Vec2{X: x, Y: y})
			bodyID := b2.CreateBody(s.WorldId, &bodyDef)
			b2.CreateCircleShape(bodyID, &shapeDef, &circle)
			s.count++
			s.row++
		}
		s.column++
	}

	return s
}

// CardHouse stacks alternating cards with a flat card at each tier.
type CardHouse struct {
	Base
}

// NewCardHouse builds the card house scene.
func NewCardHouse(ctx *SampleContext) Sample {
	s := &CardHouse{Base: NewBase(ctx)}

	if !ctx.Settings.Restart {
		ctx.Camera.Center = Vec2f{X: 0.75, Y: 0.9}
		ctx.Camera.Zoom = 25.0 * 0.05
	}

	bodyDef := b2.DefaultBodyDef()
	bodyDef.Position = b2.ToPos(b2.V2(0, -2))
	groundID := b2.CreateBody(s.WorldId, &bodyDef)
	shapeDef := b2.DefaultShapeDef()
	shapeDef.Material.Friction = b2.F(0.7)
	groundBox := b2.MakeBox(b2.F(40), b2.F(2))
	b2.CreatePolygonShape(groundID, &shapeDef, &groundBox)

	cardHeight := b2.F(0.2)
	cardThickness := b2.F(0.001)
	angle0 := b2.QFromRatio(5, 72)
	angle1 := angle0.Neg()
	angle2 := b2.QFromRatio(1, 4)
	cardBox := b2.MakeBox(cardThickness, cardHeight)
	bodyDef.Type = b2.DynamicBody

	nb := 5
	z0 := b2.QZero()
	y := cardHeight.Sub(b2.F(0.02))
	for nb > 0 {
		z := z0
		for i := range nb {
			if i != nb-1 {
				bodyDef.Position = b2.ToPos(b2.Vec2{
					X: z.Add(b2.F(0.25)),
					Y: y.Add(cardHeight).Sub(b2.F(0.015)),
				})
				bodyDef.Rotation = b2.MakeRot(angle2)
				bodyID := b2.CreateBody(s.WorldId, &bodyDef)
				b2.CreatePolygonShape(bodyID, &shapeDef, &cardBox)
			}

			bodyDef.Position = b2.ToPos(b2.Vec2{X: z, Y: y})
			bodyDef.Rotation = b2.MakeRot(angle1)
			bodyID := b2.CreateBody(s.WorldId, &bodyDef)
			b2.CreatePolygonShape(bodyID, &shapeDef, &cardBox)

			z = z.Add(b2.F(0.175))
			bodyDef.Position = b2.ToPos(b2.Vec2{X: z, Y: y})
			bodyDef.Rotation = b2.MakeRot(angle0)
			bodyID = b2.CreateBody(s.WorldId, &bodyDef)
			b2.CreatePolygonShape(bodyID, &shapeDef, &cardBox)

			z = z.Add(b2.F(0.175))
		}
		y = y.Add(cardHeight.Mul(b2.F(2))).Sub(b2.F(0.03))
		z0 = z0.Add(b2.F(0.175))
		nb--
	}

	return s
}
