package container

import "testing"

// TestArenaNestsAllocations checks the LIFO discipline and the 32-byte
// size rounding of the accounting.
func TestArenaNestsAllocations(t *testing.T) {
	arena := CreateArenaAllocator(128)

	first := arena.AllocateItem(1, "first")
	if len(first) != 32 || GetArenaAllocation(&arena) != 32 || arena.index != 32 {
		t.Fatalf("allocate(1): len=%d allocation=%d index=%d, want 32 for all",
			len(first), GetArenaAllocation(&arena), arena.index)
	}

	second := arena.AllocateItem(33, "second")
	if len(second) != 64 || arena.index != 96 {
		t.Fatalf("allocate(33): len=%d index=%d, want 64 and 96", len(second), arena.index)
	}

	// Free out of order must panic: allocate and free pairs nest.
	requirePanic(t, func() { arena.FreeItem(first) })

	arena.FreeItem(second)
	arena.FreeItem(first)
	if arena.index != 0 || GetArenaAllocation(&arena) != 0 || GetMaxArenaAllocation(&arena) != 96 {
		t.Fatalf("after frees: index=%d allocation=%d max=%d, want 0, 0, 96",
			arena.index, GetArenaAllocation(&arena), GetMaxArenaAllocation(&arena))
	}
}

// TestArenaFallsBackToHeap checks the overflow path: the entry lives on
// the heap and the arena index does not move.
func TestArenaFallsBackToHeap(t *testing.T) {
	arena := CreateArenaAllocator(32)

	inArena := arena.AllocateItem(32, "fits")
	onHeap := arena.AllocateItem(1, "overflow")
	if arena.index != 32 {
		t.Fatalf("heap fallback moved the index to %d, want 32", arena.index)
	}
	if arena.allocation != 64 || arena.maxAllocation != 64 {
		t.Fatalf("allocation=%d max=%d, want 64 and 64", arena.allocation, arena.maxAllocation)
	}

	arena.FreeItem(onHeap)
	arena.FreeItem(inArena)
	if arena.index != 0 || arena.allocation != 0 {
		t.Fatalf("after frees: index=%d allocation=%d, want 0 and 0", arena.index, arena.allocation)
	}
}

// TestArenaGrowsToPeakUsage checks the between-steps growth policy:
// capacity becomes the peak plus half, and later steps stay in the arena.
func TestArenaGrowsToPeakUsage(t *testing.T) {
	arena := CreateArenaAllocator(32)

	item := arena.AllocateItem(96, "peak")
	requirePanic(t, func() { arena.Grow() })
	arena.FreeItem(item)

	arena.Grow()
	if GetArenaCapacity(&arena) != 96+96/2 {
		t.Fatalf("capacity after grow is %d, want %d", GetArenaCapacity(&arena), 96+96/2)
	}

	again := arena.AllocateItem(96, "reuse")
	if arena.index != 96 {
		t.Fatalf("reuse still fell back to the heap, index=%d", arena.index)
	}
	arena.FreeItem(again)
}

// TestDestroyArenaAllocator releases the backing slices and resets the
// accounting before the arena leaves its owner.
func TestDestroyArenaAllocator(t *testing.T) {
	arena := CreateArenaAllocator(64)
	item := arena.AllocateItem(1, "item")
	arena.FreeItem(item)

	DestroyArenaAllocator(&arena)
	if arena.data != nil || arena.entries != nil {
		t.Fatal("destroy left arena storage reachable")
	}
	if GetArenaCapacity(&arena) != 0 || GetArenaAllocation(&arena) != 0 || GetMaxArenaAllocation(&arena) != 0 {
		t.Fatal("destroy left arena accounting behind")
	}
}

// requirePanic fails the test when fn returns normally.
func requirePanic(t *testing.T, fn func()) {
	t.Helper()
	defer func() {
		if recover() == nil {
			t.Error("the call did not panic")
		}
	}()
	fn()
}
