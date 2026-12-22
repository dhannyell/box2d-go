package container

// BitSet stores one bit per integer id in 64-bit blocks. The length of Bits
// is the block count and the capacity is the block capacity. It corresponds
// to b2BitSet in src/bitset.h.
type BitSet struct {
	Bits []uint64
}

// bitSetBlocks returns the block count that holds bitCount bits.
func bitSetBlocks(bitCount int) int {
	return (bitCount + 63) / 64
}

// CreateBitSet reserves room for bitCapacity bits with a block count of
// zero. It corresponds to b2CreateBitSet in src/bitset.c.
func CreateBitSet(bitCapacity int) BitSet {
	return BitSet{Bits: make([]uint64, 0, bitSetBlocks(bitCapacity))}
}

// SetBitCountAndClear sets the block count for bitCount bits and clears
// them. A short capacity grows by half. It corresponds to
// b2SetBitCountAndClear in src/bitset.c.
func SetBitCountAndClear(s *BitSet, bitCount int) {
	blockCount := bitSetBlocks(bitCount)
	if cap(s.Bits) < blockCount {
		newBitCapacity := bitCount + (bitCount >> 1)
		*s = CreateBitSet(newBitCapacity)
	}

	s.Bits = s.Bits[:blockCount]
	clear(s.Bits)
}

// growBitSet raises the block count. It corresponds to b2GrowBitSet in
// src/bitset.c.
func growBitSet(s *BitSet, blockCount int) {
	if blockCount <= len(s.Bits) {
		panic("box2d: the bit set does not grow")
	}
	if blockCount > cap(s.Bits) {
		newBits := make([]uint64, blockCount, blockCount+blockCount/2)
		copy(newBits, s.Bits)
		s.Bits = newBits
		return
	}

	s.Bits = s.Bits[:blockCount]
}

// InPlaceUnion ors setB into setA. Both sets must have the same block
// count. It corresponds to b2InPlaceUnion in src/bitset.c.
func InPlaceUnion(setA *BitSet, setB *BitSet) {
	if len(setA.Bits) != len(setB.Bits) {
		panic("box2d: the bit sets differ in block count")
	}
	for i := range setA.Bits {
		setA.Bits[i] |= setB.Bits[i]
	}
}

// ByteCount returns the storage reserved by the block capacity. It
// corresponds to b2GetBitSetBytes in src/bitset.h.
func (b *BitSet) ByteCount() int {
	return cap(b.Bits) * 8
}

// SetBit sets one bit. The bit must be inside the block count.
func (s *BitSet) SetBit(bitIndex int) {
	blockIndex := bitIndex / 64
	if blockIndex >= len(s.Bits) {
		panic("box2d: the bit is outside the bit set")
	}
	s.Bits[blockIndex] |= uint64(1) << (bitIndex % 64)
}

// SetBitGrow sets one bit and grows the block count when needed.
func (s *BitSet) SetBitGrow(bitIndex int) {
	blockIndex := bitIndex / 64
	if blockIndex >= len(s.Bits) {
		growBitSet(s, blockIndex+1)
	}
	s.Bits[blockIndex] |= uint64(1) << (bitIndex % 64)
}

// ClearBit clears one bit. A bit outside the block count is already clear.
func (s *BitSet) ClearBit(bitIndex int) {
	blockIndex := bitIndex / 64
	if blockIndex >= len(s.Bits) {
		return
	}
	s.Bits[blockIndex] &^= uint64(1) << (bitIndex % 64)
}

// GetBit reports one bit. A bit outside the block count is clear.
func (s *BitSet) GetBit(bitIndex int) bool {
	blockIndex := bitIndex / 64
	if blockIndex >= len(s.Bits) {
		return false
	}
	return s.Bits[blockIndex]&(uint64(1)<<(bitIndex%64)) != 0
}
