package container

import "testing"

// TestBitSetGrowsAndClears pins the block accounting: the count follows the
// requested bits, the capacity grows by half, and a clear wipes the bits.
func TestBitSetGrowsAndClears(t *testing.T) {
	s := CreateBitSet(8)
	if len(s.Bits) != 0 || cap(s.Bits) != 1 {
		t.Fatalf("CreateBitSet(8) has %d blocks and capacity %d, want 0 and 1", len(s.Bits), cap(s.Bits))
	}

	SetBitCountAndClear(&s, 200)
	if len(s.Bits) != 4 {
		t.Fatalf("200 bits need %d blocks, want 4", len(s.Bits))
	}
	if cap(s.Bits) != bitSetBlocks(300) {
		t.Errorf("the capacity is %d blocks, want %d", cap(s.Bits), bitSetBlocks(300))
	}

	s.SetBit(199)
	if !s.GetBit(199) || s.GetBit(198) {
		t.Errorf("SetBit(199) did not set only bit 199")
	}

	SetBitCountAndClear(&s, 64)
	if len(s.Bits) != 1 || s.Bits[0] != 0 {
		t.Errorf("the clear left %d blocks with bits %x", len(s.Bits), s.Bits[0])
	}
	if s.GetBit(199) {
		t.Errorf("a bit outside the count reads as set")
	}
}

// TestBitSetGrowOnSet pins SetBitGrow: a bit past the count raises the
// count and keeps the earlier bits.
func TestBitSetGrowOnSet(t *testing.T) {
	s := CreateBitSet(64)
	SetBitCountAndClear(&s, 64)
	s.SetBit(3)

	s.SetBitGrow(130)
	if len(s.Bits) != 3 {
		t.Fatalf("SetBitGrow(130) left %d blocks, want 3", len(s.Bits))
	}
	if !s.GetBit(3) || !s.GetBit(130) {
		t.Errorf("the grow lost a bit")
	}

	s.ClearBit(130)
	if s.GetBit(130) {
		t.Errorf("ClearBit(130) left the bit set")
	}
}

// TestBitSetUnion pins InPlaceUnion on equal block counts and its refusal
// of mismatched sets.
func TestBitSetUnion(t *testing.T) {
	a := CreateBitSet(128)
	b := CreateBitSet(128)
	SetBitCountAndClear(&a, 128)
	SetBitCountAndClear(&b, 128)
	a.SetBit(1)
	b.SetBit(100)

	InPlaceUnion(&a, &b)
	if !a.GetBit(1) || !a.GetBit(100) {
		t.Errorf("the union lost a bit")
	}
	if b.GetBit(1) {
		t.Errorf("the union changed the second set")
	}

	c := CreateBitSet(64)
	SetBitCountAndClear(&c, 64)
	requirePanic(t, func() { InPlaceUnion(&a, &c) })
}
