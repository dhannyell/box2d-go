// SPDX-FileCopyrightText: 2022 Erin Catto
// SPDX-License-Identifier: MIT
// Ported from shared/determinism.c of Box2D v3.2.0.

package shared

import (
	. "github.com/dhannyell/box2d-go"
)

// CreateFallingHinges is CreateFallingHinges. The scene is the cross platform
// determinism test of the reference: a wall of hinged boxes whose
// chaotic fall engages continuous collision, joint limits and the approximate
// sine and cosine of MakeRot. It returns the bodies in creation order, which
// is the order a transform hash has to read them in.
//
// falling_hinges is not a benchmark scene, so it is absent from Specs; the
// conformance suite and the Determinism sample build it directly. Both must
// supply Options.Rotation, the radian form of b2MakeRot.
func CreateFallingHinges(worldId WorldId, opts Options) []BodyId {
	if opts.Rotation == nil {
		panic("shared: falling_hinges needs Options.Rotation")
	}

	groundDef := DefaultBodyDef()
	groundDef.Position = ToPos(Vec2{Y: QFromInt(-1)})
	groundId := CreateBody(worldId, &groundDef)
	ground := MakeBox(QFromInt(40), QOne())
	shapeDef := DefaultShapeDef()
	CreatePolygonShape(groundId, &shapeDef, &ground)

	const columnCount = 4
	const rowCount = 20
	half := QMustParse("0.25")
	// The reference derives the offset as 0.4f * h, exact in binary32; the
	// literal is the nearer Q32.32 value. The rounded box it builds first is
	// replaced by a square.
	offset := QMustParse("0.1")
	box := MakeSquare(half)
	shapeDef = DefaultShapeDef()
	dx := QFromInt(10).Mul(half)
	xBase := QHalf().Neg().Mul(dx).Mul(QFromInt(columnCount - 1))
	jointDef := DefaultRevoluteJointDef()
	jointDef.EnableLimit = true
	// Turns; the reference limits are -0.1 pi and 0.2 pi.
	jointDef.LowerAngle = QFromRatio(-1, 20)
	jointDef.UpperAngle = QFromRatio(1, 10)
	jointDef.EnableSpring = true
	jointDef.Hertz = QOne()
	jointDef.DampingRatio = QOne()
	jointDef.EnableMotor = true
	jointDef.MaxMotorTorque = QMustParse("0.25")
	jointDef.Base.LocalFrameA.P = Vec2{X: half.Neg(), Y: half}
	jointDef.Base.LocalFrameB.P = Vec2{X: half.Neg(), Y: half.Neg()}
	jointDef.Base.ConstraintHertz = QFromInt(60)
	jointDef.Base.ConstraintDampingRatio = QZero()
	jointDef.Base.DrawScale = QHalf()

	bodyIds := make([]BodyId, 0, rowCount*columnCount)
	for j := range columnCount {
		x := xBase.Add(QFromInt(j).Mul(dx))
		var previous BodyId
		for i := range rowCount {
			bodyDef := DefaultBodyDef()
			bodyDef.Type = DynamicBody
			bodyDef.Position = ToPos(Vec2{X: x.Add(offset.Mul(QFromInt(i))), Y: half.Add(QFromInt(2).Mul(half).Mul(QFromInt(i)))})
			// this tests the deterministic cosine and sine functions
			angle := float32(-0.1)
			if i&1 != 0 {
				angle = 0.1
			}
			bodyDef.Rotation = opts.Rotation(angle)
			bodyId := CreateBody(worldId, &bodyDef)
			if i&1 == 0 {
				previous = bodyId
			} else {
				jointDef.Base.BodyIdA = previous
				jointDef.Base.BodyIdB = bodyId
				CreateRevoluteJoint(worldId, &jointDef)
				previous = BodyId{}
			}
			CreatePolygonShape(bodyId, &shapeDef, &box)
			bodyIds = append(bodyIds, bodyId)
		}
	}
	return bodyIds
}

// BuildFallingHinges is CreateFallingHinges in the shape of a Spec builder,
// for consumers that drive the scene by step count and never read the bodies.
func BuildFallingHinges(worldId WorldId, opts Options) StepFn {
	CreateFallingHinges(worldId, opts)
	return nil
}
