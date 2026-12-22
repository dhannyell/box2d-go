package b2

import (
	"math/bits"
	"slices"

	"github.com/dhannyell/box2d-go/internal/container"
)

// shapeRef identifies one sensor visitor. It corresponds to b2Visitor in
// src/sensor.h.
type shapeRef struct {
	shapeId    int
	generation uint16
}

// sensorHit records a shape that crossed a sensor during continuous
// collision. It corresponds to b2SensorHit in src/sensor.h.
type sensorHit struct {
	sensorId  int
	visitorId int
}

// sensor stores the double-buffered overlaps of one sensor shape and the
// visitors that crossed it in the continuous stage. It corresponds to
// b2Sensor in src/sensor.h.
type sensor struct {
	hits      []shapeRef
	overlaps1 []shapeRef
	overlaps2 []shapeRef
	shapeId   int
}

// sensorTaskContext stores the changed sensors of one worker. It
// corresponds to b2SensorTaskContext in src/sensor.h.
type sensorTaskContext struct {
	eventBits container.BitSet
}

// sensorQueryContext carries one sensor through its tree queries. It
// corresponds to b2SensorQueryContext in src/sensor.c.
type sensorQueryContext struct {
	world       *world
	sensor      *sensor
	sensorShape *shape
	transform   WorldTransform
}

// sensorQueryCallback records one exact sensor overlap. It corresponds to
// b2SensorQueryCallback in src/sensor.c.
func sensorQueryCallback(_ int, userData uint64, context *sensorQueryContext) bool {
	shapeId := int(userData)
	sensorShape := context.sensorShape
	if shapeId == sensorShape.id {
		return true
	}

	w := context.world
	otherShape := &w.shapes[shapeId]
	if !otherShape.enableSensorEvents {
		return true
	}
	if otherShape.bodyId == sensorShape.bodyId {
		return true
	}
	if !shouldShapesCollide(sensorShape.filter, otherShape.filter) {
		return true
	}

	// Custom user filter
	if (sensorShape.enableCustomFiltering || otherShape.enableCustomFiltering) && w.customFilterFcn != nil {
		idA := ShapeId{index1: int32(sensorShape.id) + 1, world0: w.worldId, generation: sensorShape.generation}
		idB := ShapeId{index1: int32(shapeId) + 1, world0: w.worldId, generation: otherShape.generation}
		if !w.customFilterFcn(idA, idB) {
			return true
		}
	}

	otherTransform := getBodyTransformQuick(w, &w.bodies[otherShape.bodyId])
	input := DistanceInput{
		ProxyA:    makeShapeDistanceProxy(sensorShape),
		ProxyB:    makeShapeDistanceProxy(otherShape),
		Transform: InvMulWorldTransforms(context.transform, otherTransform),
		UseRadii:  true,
	}
	var cache SimplexCache
	output := ComputeShapeDistance(&input, &cache, nil)

	// D-012: the sensor guard reads the scalar mode; see docs/DIVERGENCES.md.
	if !sensorOverlaps(output.Distance) {
		return true
	}

	context.sensor.overlaps2 = append(context.sensor.overlaps2, shapeRef{
		shapeId:    shapeId,
		generation: otherShape.generation,
	})
	return true
}

// compareShapeRefs orders references by shape id and then generation. It
// corresponds to b2CompareShapeRefs in src/sensor.c.
func compareShapeRefs(a, b shapeRef) bool {
	return a.shapeId < b.shapeId || a.shapeId == b.shapeId && a.generation < b.generation
}

// cmpShapeRefs is compareShapeRefs in the three-way form slices.SortFunc needs.
func cmpShapeRefs(a, b shapeRef) int {
	switch {
	case compareShapeRefs(a, b):
		return -1
	case compareShapeRefs(b, a):
		return 1
	}
	return 0
}

// sensorTask queries a range of sensors and marks changed overlap sets. It
// corresponds to b2SensorTask in src/sensor.c.
func sensorTask(startIndex, endIndex, workerIndex int, context *stepContext) {
	w := context.world
	taskContext := &w.sensorTaskContexts[workerIndex]
	queryStack := &w.taskContexts[workerIndex].queryStack

	for sensorIndex := startIndex; sensorIndex < endIndex; sensorIndex++ {
		s := &w.sensors[sensorIndex]
		s.overlaps2 = s.overlaps2[:0]

		// Append sensor hits
		s.overlaps2 = append(s.overlaps2, s.hits...)

		// Clear the hits
		s.hits = s.hits[:0]

		sensorShape := &w.shapes[s.shapeId]
		if sensorShape.sensorIndex != sensorIndex {
			panic("box2d: a sensor shape has the wrong sensor index")
		}

		b := &w.bodies[sensorShape.bodyId]
		if b.setIndex != disabledSet && sensorShape.enableSensorEvents {
			queryContext := sensorQueryContext{
				world:       w,
				sensor:      s,
				sensorShape: sensorShape,
				transform:   getBodyTransformQuick(w, b),
			}
			callback := func(proxyId int, userData uint64) bool {
				return sensorQueryCallback(proxyId, userData, &queryContext)
			}

			queryBounds := sensorShape.aabb
			maskBits := sensorShape.filter.MaskBits
			w.broadPhase.trees[StaticBody].overlapAABBStack(queryStack, queryBounds, maskBits, false, callback)
			w.broadPhase.trees[KinematicBody].overlapAABBStack(queryStack, queryBounds, maskBits, false, callback)
			w.broadPhase.trees[DynamicBody].overlapAABBStack(queryStack, queryBounds, maskBits, false, callback)
		}

		// slices.SortFunc keeps the step free of allocations; sort.Slice
		// allocates its swapper on every call.
		slices.SortFunc(s.overlaps2, cmpShapeRefs)

		// Remove duplicates from overlaps2 (sorted). Duplicates are possible
		// due to the hit events appended earlier.
		uniqueCount := 0
		for i := range s.overlaps2 {
			if uniqueCount == 0 || s.overlaps2[i].shapeId != s.overlaps2[uniqueCount-1].shapeId {
				s.overlaps2[uniqueCount] = s.overlaps2[i]
				uniqueCount++
			}
		}
		s.overlaps2 = s.overlaps2[:uniqueCount]

		index1, index2 := 0, 0
		changed := false
		for index1 < len(s.overlaps1) && index2 < len(s.overlaps2) {
			ref1 := s.overlaps1[index1]
			ref2 := s.overlaps2[index2]
			if compareShapeRefs(ref1, ref2) || compareShapeRefs(ref2, ref1) {
				changed = true
				break
			}
			index1++
			index2++
		}
		if index1 < len(s.overlaps1) || index2 < len(s.overlaps2) {
			changed = true
		}
		if changed {
			taskContext.eventBits.SetBit(sensorIndex)
		}
	}
}

// overlapSensors publishes deterministic begin and end events. It
// corresponds to b2OverlapSensors in src/sensor.c.
func overlapSensors(context *stepContext) {
	w := context.world
	if len(w.sensors) == 0 {
		return
	}

	for i := range w.workerCount {
		container.SetBitCountAndClear(&w.sensorTaskContexts[i].eventBits, len(w.sensors))
	}
	w.taskCount++
	w.executor.parallelFor(len(w.sensors), 16, sensorTask, context)

	eventBits := &w.sensorTaskContexts[0].eventBits
	for i := 1; i < w.workerCount; i++ {
		container.InPlaceUnion(eventBits, &w.sensorTaskContexts[i].eventBits)
	}
	for blockIndex := range eventBits.Bits {
		bitsWord := eventBits.Bits[blockIndex]
		for bitsWord != 0 {
			sensorIndex := 64*blockIndex + bits.TrailingZeros64(bitsWord)
			s := &w.sensors[sensorIndex]
			sensorShape := &w.shapes[s.shapeId]
			sensorShapeId := shapeIdOf(w, sensorShape)

			index1, index2 := 0, 0
			for index1 < len(s.overlaps1) && index2 < len(s.overlaps2) {
				ref1 := s.overlaps1[index1]
				ref2 := s.overlaps2[index2]

				switch {
				case compareShapeRefs(ref1, ref2):
					visitorShapeId := ShapeId{index1: int32(ref1.shapeId) + 1, world0: w.worldId, generation: ref1.generation}
					event := SensorEndTouchEvent{SensorShapeId: sensorShapeId, VisitorShapeId: visitorShapeId}
					w.sensorEndEvents[w.endEventArrayIndex] = append(w.sensorEndEvents[w.endEventArrayIndex], event)
					index1++
				case compareShapeRefs(ref2, ref1):
					visitorShapeId := ShapeId{index1: int32(ref2.shapeId) + 1, world0: w.worldId, generation: ref2.generation}
					event := SensorBeginTouchEvent{SensorShapeId: sensorShapeId, VisitorShapeId: visitorShapeId}
					w.sensorBeginEvents = append(w.sensorBeginEvents, event)
					index2++
				default:
					index1++
					index2++
				}
			}

			for index1 < len(s.overlaps1) {
				ref := s.overlaps1[index1]
				visitorShapeId := ShapeId{index1: int32(ref.shapeId) + 1, world0: w.worldId, generation: ref.generation}
				event := SensorEndTouchEvent{SensorShapeId: sensorShapeId, VisitorShapeId: visitorShapeId}
				w.sensorEndEvents[w.endEventArrayIndex] = append(w.sensorEndEvents[w.endEventArrayIndex], event)
				index1++
			}

			for index2 < len(s.overlaps2) {
				ref := s.overlaps2[index2]
				visitorShapeId := ShapeId{index1: int32(ref.shapeId) + 1, world0: w.worldId, generation: ref.generation}
				event := SensorBeginTouchEvent{SensorShapeId: sensorShapeId, VisitorShapeId: visitorShapeId}
				w.sensorBeginEvents = append(w.sensorBeginEvents, event)
				index2++
			}

			bitsWord &= bitsWord - 1
		}
	}

	for sensorIndex := range w.sensors {
		s := &w.sensors[sensorIndex]
		s.overlaps1, s.overlaps2 = s.overlaps2, s.overlaps1
	}
}

// destroySensor publishes end events and removes a sensor by swap. It
// corresponds to b2DestroySensor in src/sensor.c.
func destroySensor(w *world, sensorShape *shape) {
	sensorIndex := sensorShape.sensorIndex
	if sensorIndex < 0 || len(w.sensors) <= sensorIndex {
		panic("box2d: the sensor index is out of range")
	}

	s := &w.sensors[sensorIndex]
	sensorShapeId := shapeIdOf(w, sensorShape)
	for _, ref := range s.overlaps1 {
		visitorShapeId := ShapeId{index1: int32(ref.shapeId) + 1, world0: w.worldId, generation: ref.generation}
		event := SensorEndTouchEvent{SensorShapeId: sensorShapeId, VisitorShapeId: visitorShapeId}
		w.sensorEndEvents[w.endEventArrayIndex] = append(w.sensorEndEvents[w.endEventArrayIndex], event)
	}

	var movedIndex int
	w.sensors, movedIndex = container.RemoveSwap(w.sensors, sensorIndex)
	if movedIndex != nullIndex {
		movedSensor := &w.sensors[sensorIndex]
		movedSensorShape := &w.shapes[movedSensor.shapeId]
		movedSensorShape.sensorIndex = sensorIndex
	}
}
