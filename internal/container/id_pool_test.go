package container

import "testing"

// TestIdPoolReusesTheLastFreedIndex pins the allocation order. The order is
// part of the result: two runs that free the same indices must hand out the
// same ones again.
func TestIdPoolReusesTheLastFreedIndex(t *testing.T) {
	pool := CreateIdPool()

	for want := range 4 {
		if got := pool.AllocId(); got != want {
			t.Fatalf("AllocId = %d, want %d", got, want)
		}
	}

	pool.FreeId(1)
	pool.FreeId(3)

	if got := pool.AllocId(); got != 3 {
		t.Errorf("AllocId after free = %d, want the last freed index 3", got)
	}
	if got := pool.AllocId(); got != 1 {
		t.Errorf("AllocId after free = %d, want 1", got)
	}
	if got := pool.AllocId(); got != 4 {
		t.Errorf("AllocId with an empty free list = %d, want 4", got)
	}
}

// TestIdPoolCounts checks the two numbers that the world reports.
func TestIdPoolCounts(t *testing.T) {
	pool := CreateIdPool()
	for range 3 {
		pool.AllocId()
	}
	pool.FreeId(0)

	if got := pool.IdCount(); got != 2 {
		t.Errorf("IdCount = %d, want 2", got)
	}
	if got := pool.IdCapacity(); got != 3 {
		t.Errorf("IdCapacity = %d, want 3", got)
	}
	if !pool.IsFreeId(0) || pool.IsUsedId(0) {
		t.Errorf("index 0 is not reported as free")
	}
	if !pool.IsUsedId(2) {
		t.Errorf("index 2 is not reported as used")
	}

	pool.Destroy()
	if pool.IdCount() != 0 || pool.IdCapacity() != 0 {
		t.Errorf("the pool still reports indices after destroy")
	}
}

// TestIdPoolRejectsAnUnknownIndex checks the guard that replaced an
// assertion of the reference. Freeing an index the pool never handed out
// would corrupt every later allocation.
func TestIdPoolRejectsAnUnknownIndex(t *testing.T) {
	pool := CreateIdPool()
	pool.AllocId()

	defer func() {
		if recover() == nil {
			t.Errorf("freeing an unknown index did not panic")
		}
	}()
	pool.FreeId(7)
}
