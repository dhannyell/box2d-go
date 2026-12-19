package b2

// makeId packs two feature indices into a contact point id. It corresponds
// to B2_MAKE_ID in src/manifold.c.
func makeId(a, b int) uint16 {
	return uint16(uint8(a))<<8 | uint16(uint8(b))
}

// makeCapsule builds the two-vertex rounded polygon of a capsule. It
// corresponds to the static b2MakeCapsule in src/manifold.c.
func makeCapsule(p1, p2 Vec2, radius Q) Polygon {
	var shape Polygon
	shape.Vertices[0] = p1
	shape.Vertices[1] = p2
	shape.Centroid = Lerp(p1, p2, QHalf())

	d := p2.Sub(p1)
	// The reference asserts the length against FLT_EPSILON. The exact zero
	// is mode-aware. See D-003 and D-012.
	if !scalarEpsilon.Less(d.Dot(d)) {
		panic("box2d: degenerate capsule")
	}
	axis := d.Normalize()
	normal := RightPerp(axis)

	shape.Normals[0] = normal
	shape.Normals[1] = Neg(normal)
	shape.Count = 2
	shape.Radius = radius

	return shape
}

// CollideCircles computes the contact manifold of two circles. It
// corresponds to b2CollideCircles in src/manifold.c.
func CollideCircles(circleA *Circle, circleB *Circle, xf Transform) LocalManifold {
	var manifold LocalManifold

	pointA := circleA.Center
	pointB := TransformPoint(xf, circleB.Center)

	distance, normal := GetLengthAndNormalize(pointB.Sub(pointA))

	radiusA := circleA.Radius
	radiusB := circleB.Radius

	separation := distance.Sub(radiusA).Sub(radiusB)
	if SpeculativeDistance().Less(separation) {
		return manifold
	}

	cA := MulAdd(pointA, radiusA, normal)
	cB := MulAdd(pointB, radiusB.Neg(), normal)
	contactPointA := Lerp(cA, cB, QHalf())

	manifold.Normal = normal
	mp := &manifold.Points[0]
	mp.Point = contactPointA
	mp.Separation = separation
	mp.Id = 0
	manifold.PointCount = 1
	return manifold
}

// CollideCapsuleAndCircle computes the contact manifold of a capsule and a
// circle. It corresponds to b2CollideCapsuleAndCircle in src/manifold.c.
func CollideCapsuleAndCircle(capsuleA *Capsule, circleB *Circle, xf Transform) LocalManifold {
	var manifold LocalManifold

	// Compute the circle position in the frame of the capsule.
	pB := TransformPoint(xf, circleB.Center)

	// Compute the closest point.
	p1 := capsuleA.Center1
	p2 := capsuleA.Center2

	e := p2.Sub(p1)

	var pA Vec2
	s1 := pB.Sub(p1).Dot(e)
	s2 := p2.Sub(pB).Dot(e)
	zero := QZero()
	if s1.Less(zero) {
		// The p1 region.
		pA = p1
	} else if s2.Less(zero) {
		// The p2 region.
		pA = p2
	} else {
		// The circle collides with the segment interior.
		s := s1.Div(e.Dot(e))
		pA = MulAdd(p1, s, e)
	}

	distance, normal := GetLengthAndNormalize(pB.Sub(pA))

	radiusA := capsuleA.Radius
	radiusB := circleB.Radius
	separation := distance.Sub(radiusA).Sub(radiusB)
	if SpeculativeDistance().Less(separation) {
		return manifold
	}

	cA := MulAdd(pA, radiusA, normal)
	cB := MulAdd(pB, radiusB.Neg(), normal)
	contactPointA := Lerp(cA, cB, QHalf())

	manifold.Normal = normal
	mp := &manifold.Points[0]
	mp.Point = contactPointA
	mp.Separation = separation
	mp.Id = 0
	manifold.PointCount = 1
	return manifold
}

// CollidePolygonAndCircle computes the contact manifold of a polygon and a
// circle. It corresponds to b2CollidePolygonAndCircle in src/manifold.c.
func CollidePolygonAndCircle(polygonA *Polygon, circleB *Circle, xf Transform) LocalManifold {
	var manifold LocalManifold
	speculative := SpeculativeDistance()
	zero := QZero()
	half := QHalf()

	// Compute the circle position in the frame of the polygon.
	center := TransformPoint(xf, circleB.Center)
	radiusA := polygonA.Radius
	radiusB := circleB.Radius
	radius := radiusA.Add(radiusB)

	// Find the minimum separating edge. The seed follows D-009.
	normalIndex := 0
	separation := QMinValue()
	vertexCount := polygonA.Count
	for i := range vertexCount {
		s := polygonA.Normals[i].Dot(center.Sub(polygonA.Vertices[i]))
		if separation.Less(s) {
			separation = s
			normalIndex = i
		}
	}

	if radius.Add(speculative).Less(separation) {
		return manifold
	}

	// Vertices of the reference edge.
	vertIndex1 := normalIndex
	vertIndex2 := 0
	if vertIndex1+1 < vertexCount {
		vertIndex2 = vertIndex1 + 1
	}
	v1 := polygonA.Vertices[vertIndex1]
	v2 := polygonA.Vertices[vertIndex2]

	// Compute barycentric coordinates.
	u1 := center.Sub(v1).Dot(v2.Sub(v1))
	u2 := center.Sub(v2).Dot(v1.Sub(v2))

	// The reference guards the vertex regions with FLT_EPSILON; the guard
	// reads the scalar mode. See D-012.
	if u1.Less(zero) && scalarEpsilon.Less(separation) {
		// The circle center is closest to v1 and safely outside the polygon.
		normal := center.Sub(v1).Normalize()
		separation = center.Sub(v1).Dot(normal)
		if radius.Add(speculative).Less(separation) {
			return manifold
		}

		cA := MulAdd(v1, radiusA, normal)
		cB := MulSub(center, radiusB, normal)
		contactPointA := Lerp(cA, cB, half)

		manifold.Normal = normal
		mp := &manifold.Points[0]
		mp.Point = contactPointA
		mp.Separation = cB.Sub(cA).Dot(normal)
		mp.Id = 0
		manifold.PointCount = 1
	} else if u2.Less(zero) && scalarEpsilon.Less(separation) {
		// The circle center is closest to v2 and safely outside the polygon.
		normal := center.Sub(v2).Normalize()
		separation = center.Sub(v2).Dot(normal)
		if radius.Add(speculative).Less(separation) {
			return manifold
		}

		cA := MulAdd(v2, radiusA, normal)
		cB := MulSub(center, radiusB, normal)
		contactPointA := Lerp(cA, cB, half)

		manifold.Normal = normal
		mp := &manifold.Points[0]
		mp.Point = contactPointA
		mp.Separation = cB.Sub(cA).Dot(normal)
		mp.Id = 0
		manifold.PointCount = 1
	} else {
		// The circle center is between v1 and v2. It may be inside the
		// polygon.
		normal := polygonA.Normals[normalIndex]
		manifold.Normal = normal

		// cA is the projection of the circle center onto the reference edge.
		cA := MulAdd(center, radiusA.Sub(center.Sub(v1).Dot(normal)), normal)

		// cB is the deepest point of the circle on the reference edge.
		cB := MulSub(center, radiusB, normal)

		contactPointA := Lerp(cA, cB, half)

		mp := &manifold.Points[0]
		mp.Point = contactPointA
		mp.Separation = separation.Sub(radius)
		mp.Id = 0
		manifold.PointCount = 1
	}

	return manifold
}

// CollideCapsules computes the contact manifold of two capsules. It follows
// Ericson 5.1.9 with clipping for a second contact point and corresponds to
// b2CollideCapsules in src/manifold.c.
func CollideCapsules(capsuleA *Capsule, capsuleB *Capsule, xf Transform) LocalManifold {
	origin := capsuleA.Center1

	// Shift to the origin in frame A for round-off, a pure translation in
	// the frame of A.
	xfs := Transform{P: xf.P.Sub(origin), Q: xf.Q}

	p1 := Vec2{}
	q1 := capsuleA.Center2.Sub(origin)

	p2 := TransformPoint(xfs, capsuleB.Center1)
	q2 := TransformPoint(xfs, capsuleB.Center2)

	d1 := q1.Sub(p1)
	d2 := q2.Sub(p2)

	dd1 := d1.Dot(d1)
	dd2 := d2.Dot(d2)

	zero := QZero()
	one := QOne()
	half := QHalf()
	linearSlop := LinearSlop()

	// The reference asserts both lengths against FLT_EPSILON squared. The
	// guard reads the scalar mode. See D-003 and D-012.
	if !scalarEpsilonSq.Less(dd1) || !scalarEpsilonSq.Less(dd2) {
		panic("box2d: degenerate capsule")
	}

	r := p1.Sub(p2)
	rd1 := r.Dot(d1)
	rd2 := r.Dot(d2)

	d12 := d1.Dot(d2)

	denom := dd1.Mul(dd2).Sub(d12.Mul(d12))

	// Fraction on segment 1.
	f1 := zero
	if !denom.Eq(zero) {
		// Not parallel.
		f1 = d12.Mul(rd2).Sub(rd1.Mul(dd2)).Div(denom).Clamp(zero, one)
	}

	// Compute the point on segment 2 closest to p1 + f1 * d1.
	f2 := d12.Mul(f1).Add(rd2).Div(dd2)

	// Clamping of segment 2 requires a do over on segment 1.
	if f2.Less(zero) {
		f2 = zero
		f1 = rd1.Neg().Div(dd1).Clamp(zero, one)
	} else if one.Less(f2) {
		f2 = one
		f1 = d12.Sub(rd1).Div(dd1).Clamp(zero, one)
	}

	closest1 := MulAdd(p1, f1, d1)
	closest2 := MulAdd(p2, f2, d2)
	distanceSquared := closest1.DistanceSq(closest2)

	var manifold LocalManifold
	radiusA := capsuleA.Radius
	radiusB := capsuleB.Radius
	radius := radiusA.Add(radiusB)
	maxDistance := radius.Add(SpeculativeDistance())

	if maxDistance.Mul(maxDistance).Less(distanceSquared) {
		return manifold
	}

	distance := distanceSquared.Sqrt()

	length1, u1 := GetLengthAndNormalize(d1)
	length2, u2 := GetLengthAndNormalize(d2)

	// Does segment B project outside segment A?
	fp2 := p2.Sub(p1).Dot(u1)
	fq2 := q2.Sub(p1).Dot(u1)
	outsideA := (fp2.Cmp(zero) <= 0 && fq2.Cmp(zero) <= 0) ||
		(fp2.Cmp(length1) >= 0 && fq2.Cmp(length1) >= 0)

	// Does segment A project outside segment B?
	fp1 := p1.Sub(p2).Dot(u2)
	fq1 := q1.Sub(p2).Dot(u2)
	outsideB := (fp1.Cmp(zero) <= 0 && fq1.Cmp(zero) <= 0) ||
		(fp1.Cmp(length2) >= 0 && fq1.Cmp(length2) >= 0)

	if !outsideA && !outsideB {
		// Attempt to clip. This may yield contact points with excessive
		// separation; then the algorithm falls back to a single point.

		// Find the reference edge using SAT.
		normalA := LeftPerp(u1)
		var separationA Q
		{
			ss1 := p2.Sub(p1).Dot(normalA)
			ss2 := q2.Sub(p1).Dot(normalA)
			s1p := ss1.Min(ss2)
			s1n := ss1.Neg().Min(ss2.Neg())

			if s1n.Less(s1p) {
				separationA = s1p
			} else {
				separationA = s1n
				normalA = Neg(normalA)
			}
		}

		normalB := LeftPerp(u2)
		var separationB Q
		{
			ss1 := p1.Sub(p2).Dot(normalB)
			ss2 := q1.Sub(p2).Dot(normalB)
			s1p := ss1.Min(ss2)
			s1n := ss1.Neg().Min(ss2.Neg())

			if s1n.Less(s1p) {
				separationB = s1p
			} else {
				separationB = s1n
				normalB = Neg(normalB)
			}
		}

		// Biased to avoid feature flip-flop; upstream 0.1f * B2_LINEAR_SLOP.
		slopBias := linearSlopTenth
		if !separationA.Add(slopBias).Less(separationB) {
			manifold.Normal = normalA

			cp := p2
			cq := q2

			// Clip to p1.
			if fp2.Less(zero) && zero.Less(fq2) {
				cp = Lerp(p2, q2, zero.Sub(fp2).Div(fq2.Sub(fp2)))
			} else if fq2.Less(zero) && zero.Less(fp2) {
				cq = Lerp(q2, p2, zero.Sub(fq2).Div(fp2.Sub(fq2)))
			}

			// Clip to q1.
			if length1.Less(fp2) && fq2.Less(length1) {
				cp = Lerp(p2, q2, fp2.Sub(length1).Div(fp2.Sub(fq2)))
			} else if length1.Less(fq2) && fp2.Less(length1) {
				cq = Lerp(q2, p2, fq2.Sub(length1).Div(fq2.Sub(fp2)))
			}

			sp := cp.Sub(p1).Dot(normalA)
			sq := cq.Sub(p1).Dot(normalA)

			if sp.Cmp(distance.Add(linearSlop)) <= 0 || sq.Cmp(distance.Add(linearSlop)) <= 0 {
				mp := &manifold.Points[0]
				mp.Point = MulAdd(cp, half.Mul(radiusA.Sub(radiusB).Sub(sp)), normalA)
				mp.Separation = sp.Sub(radius)
				mp.Id = makeId(0, 0)

				mp = &manifold.Points[1]
				mp.Point = MulAdd(cq, half.Mul(radiusA.Sub(radiusB).Sub(sq)), normalA)
				mp.Separation = sq.Sub(radius)
				mp.Id = makeId(0, 1)
				manifold.PointCount = 2
			}
		} else {
			// The normal always points from A to B.
			manifold.Normal = Neg(normalB)

			cp := p1
			cq := q1

			// Clip to p2.
			if fp1.Less(zero) && zero.Less(fq1) {
				cp = Lerp(p1, q1, zero.Sub(fp1).Div(fq1.Sub(fp1)))
			} else if fq1.Less(zero) && zero.Less(fp1) {
				cq = Lerp(q1, p1, zero.Sub(fq1).Div(fp1.Sub(fq1)))
			}

			// Clip to q2.
			if length2.Less(fp1) && fq1.Less(length2) {
				cp = Lerp(p1, q1, fp1.Sub(length2).Div(fp1.Sub(fq1)))
			} else if length2.Less(fq1) && fp1.Less(length2) {
				cq = Lerp(q1, p1, fq1.Sub(length2).Div(fq1.Sub(fp1)))
			}

			sp := cp.Sub(p2).Dot(normalB)
			sq := cq.Sub(p2).Dot(normalB)

			if sp.Cmp(distance.Add(linearSlop)) <= 0 || sq.Cmp(distance.Add(linearSlop)) <= 0 {
				mp := &manifold.Points[0]
				mp.Point = MulAdd(cp, half.Mul(radiusB.Sub(radiusA).Sub(sp)), normalB)
				mp.Separation = sp.Sub(radius)
				mp.Id = makeId(0, 0)

				mp = &manifold.Points[1]
				mp.Point = MulAdd(cq, half.Mul(radiusB.Sub(radiusA).Sub(sq)), normalB)
				mp.Separation = sq.Sub(radius)
				mp.Id = makeId(1, 0)
				manifold.PointCount = 2
			}
		}
	}

	if manifold.PointCount == 0 {
		// Single point collision. The reference guards the normalization
		// with FLT_EPSILON squared; the guard reads the scalar mode (G4b).
		// See D-012.
		normal := closest2.Sub(closest1)
		if scalarEpsilonSq.Less(normal.Dot(normal)) {
			normal = normal.Normalize()
		} else {
			normal = LeftPerp(u1)
		}

		c1 := MulAdd(closest1, radiusA, normal)
		c2 := MulAdd(closest2, radiusB.Neg(), normal)

		i1, i2 := 1, 1
		if f1.Eq(zero) {
			i1 = 0
		}
		if f2.Eq(zero) {
			i2 = 0
		}

		manifold.Normal = normal
		manifold.Points[0].Point = Lerp(c1, c2, half)
		manifold.Points[0].Separation = distanceSquared.Sqrt().Sub(radius)
		manifold.Points[0].Id = makeId(i1, i2)
		manifold.PointCount = 1
	}

	// Undo the origin shift so the points are in frame A.
	for i := range manifold.PointCount {
		manifold.Points[i].Point = manifold.Points[i].Point.Add(origin)
	}

	return manifold
}

// CollideSegmentAndCapsule computes the contact manifold of a segment and a
// capsule. It corresponds to b2CollideSegmentAndCapsule in src/manifold.c.
func CollideSegmentAndCapsule(segmentA *Segment, capsuleB *Capsule, xf Transform) LocalManifold {
	capsuleA := Capsule{Center1: segmentA.Point1, Center2: segmentA.Point2}
	return CollideCapsules(&capsuleA, capsuleB, xf)
}

// CollidePolygonAndCapsule computes the contact manifold of a polygon and a
// capsule. It corresponds to b2CollidePolygonAndCapsule in src/manifold.c.
func CollidePolygonAndCapsule(polygonA *Polygon, capsuleB *Capsule, xf Transform) LocalManifold {
	polyB := makeCapsule(capsuleB.Center1, capsuleB.Center2, capsuleB.Radius)
	return CollidePolygons(polygonA, &polyB, xf)
}

// clipPolygons computes the contact points of two potentially touching
// polygon edges. It corresponds to the static b2ClipPolygons in
// src/manifold.c.
//
// It writes into manifold, which the caller has zeroed, instead of returning
// by value: a Manifold is 120 bytes and Go copies a returned struct at every
// hop, and this is the hottest path of the collide phase.
func clipPolygons(manifold *LocalManifold, polyA, polyB *Polygon, edgeA, edgeB int, flip bool) {

	// The reference polygon and the incident polygon.
	var poly1, poly2 *Polygon
	var i11, i12, i21, i22 int

	if flip {
		poly1 = polyB
		poly2 = polyA
		i11 = edgeB
		i12 = 0
		if edgeB+1 < polyB.Count {
			i12 = edgeB + 1
		}
		i21 = edgeA
		i22 = 0
		if edgeA+1 < polyA.Count {
			i22 = edgeA + 1
		}
	} else {
		poly1 = polyA
		poly2 = polyB
		i11 = edgeA
		i12 = 0
		if edgeA+1 < polyA.Count {
			i12 = edgeA + 1
		}
		i21 = edgeB
		i22 = 0
		if edgeB+1 < polyB.Count {
			i22 = edgeB + 1
		}
	}

	normal := poly1.Normals[i11]

	// The reference edge vertices.
	v11 := poly1.Vertices[i11]
	v12 := poly1.Vertices[i12]

	// The incident edge vertices.
	v21 := poly2.Vertices[i21]
	v22 := poly2.Vertices[i22]

	tangent := CrossSV(QOne(), normal)

	zero := QZero()
	lower1 := zero
	upper1 := v12.Sub(v11).Dot(tangent)

	// The incident edge points opposite the tangent due to CCW winding.
	upper2 := v21.Sub(v11).Dot(tangent)
	lower2 := v22.Sub(v11).Dot(tangent)

	// Are the segments disjoint?
	if upper2.Less(lower1) || upper1.Less(lower2) {
		return
	}

	// The reference guards each lerp span with FLT_EPSILON. In Q the span is
	// always positive here, because the disjoint test above bounds it. The
	// guard reads the scalar mode. See D-012.
	vLower := v22
	if lower2.Less(lower1) && scalarEpsilon.Less(upper2.Sub(lower2)) {
		vLower = Lerp(v22, v21, lower1.Sub(lower2).Div(upper2.Sub(lower2)))
	}

	vUpper := v21
	if upper1.Less(upper2) && scalarEpsilon.Less(upper2.Sub(lower2)) {
		vUpper = Lerp(v22, v21, upper1.Sub(lower2).Div(upper2.Sub(lower2)))
	}

	separationLower := vLower.Sub(v11).Dot(normal)
	separationUpper := vUpper.Sub(v11).Dot(normal)

	r1 := poly1.Radius
	r2 := poly2.Radius

	// Put the contact points at the midpoint, accounting for the radii.
	half := QHalf()
	vLower = MulAdd(vLower, half.Mul(r1.Sub(r2).Sub(separationLower)), normal)
	vUpper = MulAdd(vUpper, half.Mul(r1.Sub(r2).Sub(separationUpper)), normal)

	radius := r1.Add(r2)

	if !flip {
		manifold.Normal = normal
		manifold.Points[0].Point = vLower
		manifold.Points[0].Separation = separationLower.Sub(radius)
		manifold.Points[0].Id = makeId(i11, i22)
		manifold.Points[1].Point = vUpper
		manifold.Points[1].Separation = separationUpper.Sub(radius)
		manifold.Points[1].Id = makeId(i12, i21)
		manifold.PointCount = 2
	} else {
		manifold.Normal = Neg(normal)
		manifold.Points[0].Point = vUpper
		manifold.Points[0].Separation = separationUpper.Sub(radius)
		manifold.Points[0].Id = makeId(i21, i12)
		manifold.Points[1].Point = vLower
		manifold.Points[1].Separation = separationLower.Sub(radius)
		manifold.Points[1].Id = makeId(i22, i11)
		manifold.PointCount = 2
	}

}

// findMaxSeparation finds the maximum separation of poly2 from the edge
// normals of poly1. It corresponds to b2FindMaxSeparation in src/manifold.c.
func findMaxSeparation(poly1, poly2 *Polygon) (Q, int) {
	count1 := poly1.Count
	count2 := poly2.Count

	bestIndex := 0
	// The seed follows D-009.
	maxSeparation := QMinValue()
	for i := range count1 {
		// Get the poly1 normal and vertex.
		n := poly1.Normals[i]
		v1 := poly1.Vertices[i]

		// Find the deepest poly2 point for normal i.
		si := QMaxValue()
		for j := range count2 {
			sij := n.Dot(poly2.Vertices[j].Sub(v1))
			if sij.Less(si) {
				si = sij
			}
		}

		if maxSeparation.Less(si) {
			maxSeparation = si
			bestIndex = i
		}
	}

	return maxSeparation, bestIndex
}

// CollidePolygons computes the contact manifold of two rounded polygons with
// the separating axis test and edge clipping. It corresponds to
// b2CollidePolygons in src/manifold.c.
func CollidePolygons(polygonA *Polygon, polygonB *Polygon, xf Transform) LocalManifold {
	var manifold LocalManifold
	collidePolygonsInto(&manifold, polygonA, polygonB, xf)
	return manifold
}

// collidePolygonsInto is CollidePolygons writing into a zeroed manifold. The
// contact update calls it directly so the result lands in the contact
// without passing through three return-by-value copies.
func collidePolygonsInto(manifold *LocalManifold, polygonA *Polygon, polygonB *Polygon, xf Transform) {
	origin := polygonA.Vertices[0]
	speculativeDistance := SpeculativeDistance()
	zero := QZero()
	one := QOne()
	half := QHalf()

	// Shift to the origin in frame A for round-off, a pure translation in
	// the frame of A.
	xfs := Transform{P: xf.P.Sub(origin), Q: xf.Q}

	var localPolyA Polygon
	localPolyA.Count = polygonA.Count
	localPolyA.Radius = polygonA.Radius
	localPolyA.Vertices[0] = Vec2{}
	localPolyA.Normals[0] = polygonA.Normals[0]
	for i := 1; i < localPolyA.Count; i++ {
		localPolyA.Vertices[i] = polygonA.Vertices[i].Sub(origin)
		localPolyA.Normals[i] = polygonA.Normals[i]
	}

	// Put polygon B in the frame of polygon A to reduce round-off error.
	var localPolyB Polygon
	localPolyB.Count = polygonB.Count
	localPolyB.Radius = polygonB.Radius
	for i := range localPolyB.Count {
		localPolyB.Vertices[i] = TransformPoint(xfs, polygonB.Vertices[i])
		localPolyB.Normals[i] = RotateVector(xfs.Q, polygonB.Normals[i])
	}

	radius := localPolyA.Radius.Add(localPolyB.Radius)

	separationA, edgeA := findMaxSeparation(&localPolyA, &localPolyB)
	if speculativeDistance.Add(radius).Less(separationA) {
		return
	}

	separationB, edgeB := findMaxSeparation(&localPolyB, &localPolyA)
	if speculativeDistance.Add(radius).Less(separationB) {
		return
	}

	// Find the incident edge.
	var flip bool
	if separationA.Cmp(separationB) >= 0 {
		flip = false

		searchDirection := localPolyA.Normals[edgeA]

		// Find the incident edge on polygon B.
		edgeB = 0
		minDot := QMaxValue()
		for i := range localPolyB.Count {
			dot := searchDirection.Dot(localPolyB.Normals[i])
			if dot.Less(minDot) {
				minDot = dot
				edgeB = i
			}
		}
	} else {
		flip = true

		searchDirection := localPolyB.Normals[edgeB]

		// Find the incident edge on polygon A.
		edgeA = 0
		minDot := QMaxValue()
		for i := range localPolyA.Count {
			dot := searchDirection.Dot(localPolyA.Normals[i])
			if dot.Less(minDot) {
				minDot = dot
				edgeA = i
			}
		}
	}

	// The slop keeps vertex-vertex normals safely normalizable; upstream
	// 0.1f * B2_LINEAR_SLOP.
	slopBias := linearSlopTenth
	if slopBias.Less(separationA) || slopBias.Less(separationB) {
		// The edges are disjoint. Find the closest points of the reference
		// edge and the incident edge.
		i11 := edgeA
		i12 := 0
		if edgeA+1 < localPolyA.Count {
			i12 = edgeA + 1
		}
		i21 := edgeB
		i22 := 0
		if edgeB+1 < localPolyB.Count {
			i22 = edgeB + 1
		}

		v11 := localPolyA.Vertices[i11]
		v12 := localPolyA.Vertices[i12]
		v21 := localPolyB.Vertices[i21]
		v22 := localPolyB.Vertices[i22]

		result := ComputeSegmentDistance(v11, v12, v21, v22)

		// The reference asserts a positive squared distance. See D-003.
		if result.DistanceSquared.Eq(zero) {
			panic("box2d: coincident polygon edges")
		}
		distance := result.DistanceSquared.Sqrt()
		separation := distance.Sub(radius)

		if speculativeDistance.Less(distance.Sub(radius)) {
			// This can happen in the vertex-vertex case.
			return
		}

		// Attempt to clip the edges.
		clipPolygons(manifold, &localPolyA, &localPolyB, edgeA, edgeB, flip)

		minSeparation := QMaxValue()
		for i := range manifold.PointCount {
			minSeparation = minSeparation.Min(manifold.Points[i].Separation)
		}

		// Does vertex-vertex have a substantially larger separation?
		if separation.Add(slopBias).Less(minSeparation) {
			if result.Fraction1.Eq(zero) && result.Fraction2.Eq(zero) {
				// v11 versus v21, scaled by the reciprocal of the distance
				// (D-006).
				normal := makeRecip(distance).scaleVec(v21.Sub(v11))

				c1 := MulAdd(v11, localPolyA.Radius, normal)
				c2 := MulAdd(v21, localPolyB.Radius.Neg(), normal)

				manifold.Normal = normal
				manifold.Points[0].Point = Lerp(c1, c2, half)
				manifold.Points[0].Separation = distance.Sub(radius)
				manifold.Points[0].Id = makeId(i11, i21)
				manifold.PointCount = 1
			} else if result.Fraction1.Eq(zero) && result.Fraction2.Eq(one) {
				// v11 versus v22.
				normal := makeRecip(distance).scaleVec(v22.Sub(v11))

				c1 := MulAdd(v11, localPolyA.Radius, normal)
				c2 := MulAdd(v22, localPolyB.Radius.Neg(), normal)

				manifold.Normal = normal
				manifold.Points[0].Point = Lerp(c1, c2, half)
				manifold.Points[0].Separation = distance.Sub(radius)
				manifold.Points[0].Id = makeId(i11, i22)
				manifold.PointCount = 1
			} else if result.Fraction1.Eq(one) && result.Fraction2.Eq(zero) {
				// v12 versus v21.
				normal := makeRecip(distance).scaleVec(v21.Sub(v12))

				c1 := MulAdd(v12, localPolyA.Radius, normal)
				c2 := MulAdd(v21, localPolyB.Radius.Neg(), normal)

				manifold.Normal = normal
				manifold.Points[0].Point = Lerp(c1, c2, half)
				manifold.Points[0].Separation = distance.Sub(radius)
				manifold.Points[0].Id = makeId(i12, i21)
				manifold.PointCount = 1
			} else if result.Fraction1.Eq(one) && result.Fraction2.Eq(one) {
				// v12 versus v22.
				normal := makeRecip(distance).scaleVec(v22.Sub(v12))

				c1 := MulAdd(v12, localPolyA.Radius, normal)
				c2 := MulAdd(v22, localPolyB.Radius.Neg(), normal)

				manifold.Normal = normal
				manifold.Points[0].Point = Lerp(c1, c2, half)
				manifold.Points[0].Separation = distance.Sub(radius)
				manifold.Points[0].Id = makeId(i12, i22)
				manifold.PointCount = 1
			}
		}
	} else {
		// The polygons overlap.
		clipPolygons(manifold, &localPolyA, &localPolyB, edgeA, edgeB, flip)
	}

	// Undo the origin shift so the points are in frame A.
	for i := range manifold.PointCount {
		manifold.Points[i].Point = manifold.Points[i].Point.Add(origin)
	}
}

// CollideSegmentAndCircle computes the contact manifold of a segment and a
// circle. It corresponds to b2CollideSegmentAndCircle in src/manifold.c.
func CollideSegmentAndCircle(segmentA *Segment, circleB *Circle, xf Transform) LocalManifold {
	capsuleA := Capsule{Center1: segmentA.Point1, Center2: segmentA.Point2}
	return CollideCapsuleAndCircle(&capsuleA, circleB, xf)
}

// CollideSegmentAndPolygon computes the contact manifold of a segment and a
// polygon. It corresponds to b2CollideSegmentAndPolygon in src/manifold.c.
func CollideSegmentAndPolygon(segmentA *Segment, polygonB *Polygon, xf Transform) LocalManifold {
	polygonA := makeCapsule(segmentA.Point1, segmentA.Point2, QZero())
	return CollidePolygons(&polygonA, polygonB, xf)
}

// CollideChainSegmentAndCircle computes the contact manifold of a one-sided
// chain segment and a circle. It corresponds to
// b2CollideChainSegmentAndCircle in src/manifold.c.
func CollideChainSegmentAndCircle(segmentA *ChainSegment, circleB *Circle, xf Transform) LocalManifold {
	var manifold LocalManifold
	zero := QZero()

	// Compute the circle in the frame of the segment.
	pB := TransformPoint(xf, circleB.Center)

	p1 := segmentA.Segment.Point1
	p2 := segmentA.Segment.Point2
	e := p2.Sub(p1)

	// The normal points to the right; the collision is one-sided.
	offset := RightPerp(e).Dot(pB.Sub(p1))
	if offset.Less(zero) {
		return manifold
	}

	// Barycentric coordinates.
	u := e.Dot(p2.Sub(pB))
	v := e.Dot(pB.Sub(p1))

	var pA Vec2

	if v.Cmp(zero) <= 0 {
		// Behind point1. Is pB in the Voronoi region of the previous edge?
		prevEdge := p1.Sub(segmentA.Ghost1)
		uPrev := prevEdge.Dot(pB.Sub(p1))
		if uPrev.Cmp(zero) <= 0 {
			return manifold
		}

		pA = p1
	} else if u.Cmp(zero) <= 0 {
		// Ahead of point2. Is pB in the Voronoi region of the next edge?
		nextEdge := segmentA.Ghost2.Sub(p2)
		vNext := nextEdge.Dot(pB.Sub(p2))
		if zero.Less(vNext) {
			return manifold
		}

		pA = p2
	} else {
		// D-006: pA scales by the reciprocal of e dot e.
		ee := e.Dot(e)
		if zero.Less(ee) {
			pA = makeRecip(ee).scaleVec(p1.Mul(u).Add(p2.Mul(v)))
		} else {
			pA = p1
		}
	}

	distance, normal := GetLengthAndNormalize(pB.Sub(pA))

	radius := circleB.Radius
	separation := distance.Sub(radius)
	if SpeculativeDistance().Less(separation) {
		return manifold
	}

	cA := pA
	cB := MulAdd(pB, radius.Neg(), normal)
	contactPointA := Lerp(cA, cB, QHalf())

	manifold.Normal = normal

	mp := &manifold.Points[0]
	mp.Point = contactPointA
	mp.Separation = separation
	mp.Id = 0
	manifold.PointCount = 1
	return manifold
}

// CollideChainSegmentAndCapsule treats the capsule as a rounded polygon
// and defers to the polygon routine. It corresponds to
// b2CollideChainSegmentAndCapsule in src/manifold.c.
func CollideChainSegmentAndCapsule(segmentA *ChainSegment, capsuleB *Capsule, xf Transform, cache *SimplexCache) LocalManifold {
	polyB := makeCapsule(capsuleB.Center1, capsuleB.Center2, capsuleB.Radius)
	return CollideChainSegmentAndPolygon(segmentA, &polyB, xf, cache)
}

// clipSegments clips segment b against segment a along the normal and
// always yields two points. It corresponds to the static b2ClipSegments in
// src/manifold.c.
func clipSegments(a1, a2, b1, b2 Vec2, normal Vec2, ra, rb Q, id1, id2 uint16) LocalManifold {
	var manifold LocalManifold

	tangent := LeftPerp(normal)

	zero := QZero()

	// Barycentric coordinates of each point relative to a1 along the tangent.
	lower1 := zero
	upper1 := a2.Sub(a1).Dot(tangent)

	// The incident edge points opposite the tangent due to CCW winding.
	upper2 := b1.Sub(a1).Dot(tangent)
	lower2 := b2.Sub(a1).Dot(tangent)

	// Do the segments overlap?
	if upper2.Less(lower1) || upper1.Less(lower2) {
		return manifold
	}

	// The reference guards each lerp span with FLT_EPSILON. In Q the span is
	// always positive here, because the overlap test above bounds it. The
	// guard reads the scalar mode. See D-012.
	vLower := b2
	if lower2.Less(lower1) && scalarEpsilon.Less(upper2.Sub(lower2)) {
		vLower = Lerp(b2, b1, lower1.Sub(lower2).Div(upper2.Sub(lower2)))
	}

	vUpper := b1
	if upper1.Less(upper2) && scalarEpsilon.Less(upper2.Sub(lower2)) {
		vUpper = Lerp(b2, b1, upper1.Sub(lower2).Div(upper2.Sub(lower2)))
	}

	separationLower := vLower.Sub(a1).Dot(normal)
	separationUpper := vUpper.Sub(a1).Dot(normal)

	// Put the contact points at the midpoint, accounting for the radii.
	half := QHalf()
	vLower = MulAdd(vLower, half.Mul(ra.Sub(rb).Sub(separationLower)), normal)
	vUpper = MulAdd(vUpper, half.Mul(ra.Sub(rb).Sub(separationUpper)), normal)

	radius := ra.Add(rb)

	manifold.Normal = normal
	manifold.Points[0].Point = vLower
	manifold.Points[0].Separation = separationLower.Sub(radius)
	manifold.Points[0].Id = id1
	manifold.Points[1].Point = vUpper
	manifold.Points[1].Separation = separationUpper.Sub(radius)
	manifold.Points[1].Id = id2
	manifold.PointCount = 2

	return manifold
}

// normalType classifies a normal against the Gauss map of a chain segment.
// It corresponds to enum b2NormalType in src/manifold.c.
type normalType int

const (
	// normalSkip: the normal is non-smooth relative to a convex vertex and
	// should be skipped.
	normalSkip normalType = iota

	// normalAdmit: the normal is smooth relative to a convex vertex and
	// should be used for collision.
	normalAdmit

	// normalSnap: the normal is in the region of a concave vertex and
	// should snap to the segment normal.
	normalSnap
)

// chainSegmentParams carries the neighbor data of a chain segment. It
// corresponds to struct b2ChainSegmentParams in src/manifold.c.
type chainSegmentParams struct {
	edge1   Vec2
	normal0 Vec2
	normal2 Vec2
	convex1 bool
	convex2 bool
}

// classifyNormal evaluates the Gauss map of a chain segment. See
// https://box2d.org/posts/2020/06/ghost-collisions/. It corresponds to the
// static b2ClassifyNormal in src/manifold.c.
func classifyNormal(params chainSegmentParams, normal Vec2) normalType {
	zero := QZero()
	sinTol := chainSegmentTolerance

	if !zero.Less(normal.Dot(params.edge1)) {
		// Normal points towards the segment tail
		if params.convex1 {
			if sinTol.Less(Cross(normal, params.normal0)) {
				return normalSkip
			}

			return normalAdmit
		}

		return normalSnap
	}

	// Normal points towards segment head
	if params.convex2 {
		if sinTol.Less(Cross(params.normal2, normal)) {
			return normalSkip
		}

		return normalAdmit
	}

	return normalSnap
}

// CollideChainSegmentAndPolygon computes the manifold between a chain
// segment and a polygon. The cache warm starts the distance solver
// between calls. It corresponds to b2CollideChainSegmentAndPolygon in
// src/manifold.c.
func CollideChainSegmentAndPolygon(segmentA *ChainSegment, polygonB *Polygon, xf Transform, cache *SimplexCache) LocalManifold {
	var manifold LocalManifold
	zero := QZero()

	centroidB := TransformPoint(xf, polygonB.Centroid)
	radiusB := polygonB.Radius

	p1 := segmentA.Segment.Point1
	p2 := segmentA.Segment.Point2

	edge1 := p2.Sub(p1).Normalize()

	var smoothParams chainSegmentParams
	smoothParams.edge1 = edge1

	convexTol := chainSegmentTolerance
	edge0 := p1.Sub(segmentA.Ghost1).Normalize()
	smoothParams.normal0 = RightPerp(edge0)
	smoothParams.convex1 = !Cross(edge0, edge1).Less(convexTol)

	edge2 := segmentA.Ghost2.Sub(p2).Normalize()
	smoothParams.normal2 = RightPerp(edge2)
	smoothParams.convex2 = !Cross(edge1, edge2).Less(convexTol)

	// Normal points to the right
	normal1 := RightPerp(edge1)
	behind1 := normal1.Dot(centroidB.Sub(p1)).Less(zero)
	behind0 := true
	behind2 := true
	if smoothParams.convex1 {
		behind0 = smoothParams.normal0.Dot(centroidB.Sub(p1)).Less(zero)
	}

	if smoothParams.convex2 {
		behind2 = smoothParams.normal2.Dot(centroidB.Sub(p2)).Less(zero)
	}

	if behind1 && behind0 && behind2 {
		// one-sided collision
		return manifold
	}

	// Get polygonB in frameA
	count := polygonB.Count
	var vertices, normals [MaxPolygonVertices]Vec2
	for i := range count {
		vertices[i] = TransformPoint(xf, polygonB.Vertices[i])
		normals[i] = RotateVector(xf.Q, polygonB.Normals[i])
	}

	// Distance doesn't work correctly with partial polygons
	var input DistanceInput
	input.ProxyA = MakeProxy([]Vec2{segmentA.Segment.Point1, segmentA.Segment.Point2}, zero)
	input.ProxyB = MakeProxy(vertices[:count], zero)
	input.Transform = TransformIdentity()
	input.UseRadii = false

	output := ComputeShapeDistance(&input, cache, nil)

	if radiusB.Add(speculativeDistance).Less(output.Distance) {
		return manifold
	}

	// Snap concave normals for partial polygon
	n0 := normal1
	if smoothParams.convex1 {
		n0 = smoothParams.normal0
	}
	n2 := normal1
	if smoothParams.convex2 {
		n2 = smoothParams.normal2
	}

	// Index of incident vertex on polygon
	incidentIndex := -1
	incidentNormal := -1

	if !behind1 && linearSlopTenth.Less(output.Distance) {
		// The closest features may be two vertices or an edge and a vertex even when there should
		// be face contact

		if cache.Count == 1 {
			// vertex-vertex collision
			pA := output.PointA
			pB := output.PointB

			normal := pB.Sub(pA).Normalize()

			ntype := classifyNormal(smoothParams, normal)
			if ntype == normalSkip {
				return manifold
			}

			if ntype == normalAdmit {
				manifold.Normal = normal
				cp := &manifold.Points[0]
				cp.Point = pA
				cp.Separation = output.Distance.Sub(radiusB)
				cp.Id = makeId(int(cache.IndexA[0]), int(cache.IndexB[0]))
				manifold.PointCount = 1
				return manifold
			}

			// fall through normalSnap
			incidentIndex = int(cache.IndexB[0])
		} else {
			// vertex-edge collision
			if cache.Count != 2 {
				panic("box2d: the chain segment distance cache is not an edge")
			}

			ia1 := int(cache.IndexA[0])
			ia2 := int(cache.IndexA[1])
			ib1 := int(cache.IndexB[0])
			ib2 := int(cache.IndexB[1])

			if ia1 == ia2 {
				// 1 point on A, expect 2 points on B
				if ib1 == ib2 {
					panic("box2d: the chain segment distance cache repeats a polygon vertex")
				}

				// Find polygon normal most aligned with vector between closest points.
				// This effectively sorts ib1 and ib2
				normalB := output.PointA.Sub(output.PointB)
				dot1 := normalB.Dot(normals[ib1])
				dot2 := normalB.Dot(normals[ib2])
				ib := ib2
				if dot2.Less(dot1) {
					ib = ib1
				}

				// Use accurate normal
				normalB = normals[ib]

				ntype := classifyNormal(smoothParams, Neg(normalB))
				if ntype == normalSkip {
					return manifold
				}

				if ntype == normalAdmit {
					// Get polygon edge associated with normal
					ib1 = ib
					ib2 = 0
					if ib < count-1 {
						ib2 = ib + 1
					}

					b1 := vertices[ib1]
					b2 := vertices[ib2]

					// Find incident segment vertex
					dot1 = normalB.Dot(p1.Sub(b1))
					dot2 = normalB.Dot(p2.Sub(b1))

					if dot1.Less(dot2) {
						if n0.Dot(normalB).Less(normal1.Dot(normalB)) {
							// Neighbor is incident
							return manifold
						}
					} else {
						if n2.Dot(normalB).Less(normal1.Dot(normalB)) {
							// Neighbor is incident
							return manifold
						}
					}

					manifold = clipSegments(b1, b2, p1, p2, normalB, radiusB, zero, makeId(ib1, 1), makeId(ib2, 0))

					if manifold.PointCount != 0 && manifold.PointCount != 2 {
						panic("box2d: the segment clip produced one point")
					}
					if manifold.PointCount == 2 {
						manifold.Normal = Neg(normalB)
					}
					return manifold
				}

				// fall through normalSnap
				incidentNormal = ib
			} else {
				// Get index of incident polygonB vertex
				dot1 := normal1.Dot(vertices[ib1].Sub(p1))
				dot2 := normal1.Dot(vertices[ib2].Sub(p2))
				incidentIndex = ib2
				if dot1.Less(dot2) {
					incidentIndex = ib1
				}
			}
		}
	} else {
		// SAT edge normal. The FLT_MAX seeds become the Q extremes (D-009).
		edgeSeparation := QMaxValue()

		for i := range count {
			s := normal1.Dot(vertices[i].Sub(p1))
			if s.Less(edgeSeparation) {
				edgeSeparation = s
				incidentIndex = i
			}
		}

		// Check convex neighbor for edge separation
		if smoothParams.convex1 {
			s0 := QMaxValue()

			for i := range count {
				s := smoothParams.normal0.Dot(vertices[i].Sub(p1))
				if s.Less(s0) {
					s0 = s
				}
			}

			if edgeSeparation.Less(s0) {
				edgeSeparation = s0

				// Indicate neighbor owns edge separation
				incidentIndex = -1
			}
		}

		// Check convex neighbor for edge separation
		if smoothParams.convex2 {
			s2 := QMaxValue()

			for i := range count {
				s := smoothParams.normal2.Dot(vertices[i].Sub(p2))
				if s.Less(s2) {
					s2 = s
				}
			}

			if edgeSeparation.Less(s2) {
				edgeSeparation = s2

				// Indicate neighbor owns edge separation
				incidentIndex = -1
			}
		}

		// SAT polygon normals
		polygonSeparation := QMinValue()
		referenceIndex := -1

		for i := range count {
			n := normals[i]

			ntype := classifyNormal(smoothParams, Neg(n))
			if ntype != normalAdmit {
				continue
			}

			p := vertices[i]
			s := n.Dot(p2.Sub(p)).Min(n.Dot(p1.Sub(p)))

			if polygonSeparation.Less(s) {
				polygonSeparation = s
				referenceIndex = i
			}
		}

		if edgeSeparation.Less(polygonSeparation) {
			ia1 := referenceIndex
			ia2 := 0
			if ia1 < count-1 {
				ia2 = ia1 + 1
			}
			a1 := vertices[ia1]
			a2 := vertices[ia2]

			n := normals[ia1]

			dot1 := n.Dot(p1.Sub(a1))
			dot2 := n.Dot(p2.Sub(a1))

			if dot1.Less(dot2) {
				if n0.Dot(n).Less(normal1.Dot(n)) {
					// Neighbor is incident
					return manifold
				}
			} else {
				if n2.Dot(n).Less(normal1.Dot(n)) {
					// Neighbor is incident
					return manifold
				}
			}

			manifold = clipSegments(a1, a2, p1, p2, normals[ia1], radiusB, zero, makeId(ia1, 1), makeId(ia2, 0))

			if manifold.PointCount != 0 && manifold.PointCount != 2 {
				panic("box2d: the segment clip produced one point")
			}
			if manifold.PointCount == 2 {
				manifold.Normal = Neg(normals[ia1])
			}

			return manifold
		}

		if incidentIndex == -1 {
			// neighboring segment is the separating axis
			return manifold
		}

		// fall through segment normal axis
	}

	if incidentNormal == -1 && incidentIndex == -1 {
		panic("box2d: the chain segment found no incident feature")
	}

	// Segment normal

	// Find incident polygon normal: normal adjacent to deepest vertex that is most anti-parallel to segment normal
	var b1, b2 Vec2
	var ib1, ib2 int

	if incidentNormal != -1 {
		ib1 = incidentNormal
		ib2 = 0
		if ib1 < count-1 {
			ib2 = ib1 + 1
		}
		b1 = vertices[ib1]
		b2 = vertices[ib2]
	} else {
		i2 := incidentIndex
		i1 := count - 1
		if i2 > 0 {
			i1 = i2 - 1
		}
		d1 := normal1.Dot(normals[i1])
		d2 := normal1.Dot(normals[i2])
		if d1.Less(d2) {
			ib1, ib2 = i1, i2
			b1 = vertices[ib1]
			b2 = vertices[ib2]
		} else {
			ib1 = i2
			ib2 = 0
			if i2 < count-1 {
				ib2 = i2 + 1
			}
			b1 = vertices[ib1]
			b2 = vertices[ib2]
		}
	}

	manifold = clipSegments(p1, p2, b1, b2, normal1, zero, radiusB, makeId(0, ib2), makeId(1, ib1))

	if manifold.PointCount != 0 && manifold.PointCount != 2 {
		panic("box2d: the segment clip produced one point")
	}
	return manifold
}
