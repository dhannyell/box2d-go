package container

import "testing"

// TestShapePairKeyIsOrderFree checks the key contract: one key per pair,
// in either order, and no clash between distinct pairs.
func TestShapePairKeyIsOrderFree(t *testing.T) {
	if ShapePairKey(3, 7) != ShapePairKey(7, 3) {
		t.Fatal("the pair key depends on the argument order")
	}
	if ShapePairKey(3, 7) == ShapePairKey(3, 8) {
		t.Fatal("distinct pairs share a key")
	}
}

// TestHashSetAddsAndRemovesKeys covers the membership contract, including
// the duplicate report and the miss report.
func TestHashSetAddsAndRemovesKeys(t *testing.T) {
	set := CreateSet(16)

	if set.AddKey(ShapePairKey(1, 2)) {
		t.Fatal("a new key reported as already present")
	}
	if !set.AddKey(ShapePairKey(1, 2)) {
		t.Fatal("a duplicate key reported as new")
	}
	if !set.ContainsKey(ShapePairKey(2, 1)) {
		t.Fatal("the reversed pair is missing")
	}
	if set.Count != 1 {
		t.Fatalf("count %d, want 1", set.Count)
	}

	if !set.RemoveKey(ShapePairKey(1, 2)) {
		t.Fatal("a present key was not removed")
	}
	if set.RemoveKey(ShapePairKey(1, 2)) {
		t.Fatal("an absent key reported as removed")
	}
	if set.ContainsKey(ShapePairKey(1, 2)) || set.Count != 0 {
		t.Fatal("the set is not empty after the removal")
	}
}

// TestHashSetGrowsAndKeepsEveryKey pushes past the growth threshold and
// then removes half the keys, so the probe chain repair runs under
// collisions.
func TestHashSetGrowsAndKeepsEveryKey(t *testing.T) {
	set := CreateSet(16)

	const n = 200
	for i := range n {
		if set.AddKey(ShapePairKey(i, i+1)) {
			t.Fatalf("key %d reported as already present", i)
		}
	}
	if set.Count != n {
		t.Fatalf("count %d, want %d", set.Count, n)
	}
	if len(set.Items)&(len(set.Items)-1) != 0 {
		t.Fatalf("capacity %d is not a power of two", len(set.Items))
	}

	// Remove the even pairs; every odd pair must survive the chain repair.
	for i := 0; i < n; i += 2 {
		if !set.RemoveKey(ShapePairKey(i, i+1)) {
			t.Fatalf("key %d was not removed", i)
		}
	}
	for i := range n {
		want := i%2 == 1
		if set.ContainsKey(ShapePairKey(i, i+1)) != want {
			t.Fatalf("key %d membership is %v, want %v", i, !want, want)
		}
	}
	if set.Count != n/2 {
		t.Fatalf("count %d, want %d", set.Count, n/2)
	}
}

// TestHashSetClearAndDestroy checks the two ownership operations: clear keeps
// the allocation reusable, while destroy releases it.
func TestHashSetClearAndDestroy(t *testing.T) {
	set := CreateSet(32)
	capacity := len(set.Items)
	bytes := set.ByteCount()
	set.AddKey(ShapePairKey(1, 2))
	set.AddKey(ShapePairKey(3, 4))

	ClearSet(&set)
	if set.Count != 0 || len(set.Items) != capacity || set.ByteCount() != bytes {
		t.Fatal("clear changed the set allocation")
	}
	for _, item := range set.Items {
		if item != (SetItem{}) {
			t.Fatal("clear left an occupied slot")
		}
	}
	if set.AddKey(ShapePairKey(5, 6)) {
		t.Fatal("a key added after clear reported as present")
	}

	DestroySet(&set)
	if set.Items != nil || set.Count != 0 || set.ByteCount() != 0 {
		t.Fatal("destroy left set storage or accounting behind")
	}
}
