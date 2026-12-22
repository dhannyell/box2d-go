package container

import (
	"math/bits"
	"unsafe"
)

// ShapePairKey builds the ordered 64-bit key of a shape pair, so the pair
// (a, b) and the pair (b, a) share one key. It corresponds to
// B2_SHAPE_PAIR_KEY in src/table.h.
func ShapePairKey(k1, k2 int) uint64 {
	if k1 < k2 {
		return uint64(k1)<<32 | uint64(k2)
	}
	return uint64(k2)<<32 | uint64(k1)
}

// SetItem is one slot of the hash set. It corresponds to b2SetItem in
// src/table.h.
type SetItem struct {
	Key  uint64
	Hash uint32
}

// HashSet is an open-addressing set of 64-bit keys. A key of zero is the
// empty sentinel and is not valid. The set only answers membership, so its
// internal slot order never enters a simulation result. It corresponds to
// b2HashSet in src/table.h.
type HashSet struct {
	Items []SetItem
	Count int
}

// CreateSet makes a set with the capacity rounded up to a power of two.
// It corresponds to b2CreateSet in src/table.c.
func CreateSet(capacity int) HashSet {
	n := 16
	if capacity > 16 {
		n = 1 << bits.Len(uint(capacity-1))
	}
	return HashSet{Items: make([]SetItem, n)}
}

// DestroySet releases the set storage. It corresponds to b2DestroySet in
// src/table.c.
func DestroySet(s *HashSet) {
	s.Items = nil
	s.Count = 0
}

// ClearSet removes every key without releasing the reserved storage. It
// corresponds to b2ClearSet in src/table.c.
func ClearSet(s *HashSet) {
	clear(s.Items)
	s.Count = 0
}

// ByteCount returns the storage occupied by the item array. It corresponds
// to b2GetHashSetBytes in src/table.c.
func (s *HashSet) ByteCount() int {
	return len(s.Items) * int(unsafe.Sizeof(SetItem{}))
}

// KeyHash mixes the key with the 64-bit Murmur finalizer. The keys come
// from pairs of small increasing integers, so a weak hash would collide.
// It corresponds to b2KeyHash in src/table.c.
func KeyHash(key uint64) uint32 {
	h := key
	h ^= h >> 33
	h *= 0xff51afd7ed558ccd
	h ^= h >> 33
	h *= 0xc4ceb9fe1a85ec53
	h ^= h >> 33
	return uint32(h)
}

// findSlot probes linearly from the home slot of the hash. It corresponds
// to b2FindSlot in src/table.c.
func (s *HashSet) findSlot(key uint64, hash uint32) int {
	mask := uint32(len(s.Items) - 1)
	index := hash & mask
	for s.Items[index].Hash != 0 && s.Items[index].Key != key {
		index = (index + 1) & mask
	}
	return int(index)
}

// addKeyHaveCapacity fills the slot of a key that is not in the set. It
// corresponds to b2AddKeyHaveCapacity in src/table.c.
func (s *HashSet) addKeyHaveCapacity(key uint64, hash uint32) {
	index := s.findSlot(key, hash)
	if s.Items[index].Hash != 0 {
		panic("box2d: hash set slot occupied")
	}

	s.Items[index] = SetItem{Key: key, Hash: hash}
	s.Count++
}

// grow doubles the capacity and rehashes every item. It corresponds to
// b2GrowTable in src/table.c.
func (s *HashSet) grow() {
	oldItems := s.Items
	oldCount := s.Count

	s.Count = 0
	s.Items = make([]SetItem, 2*len(oldItems))

	for _, item := range oldItems {
		if item.Hash == 0 {
			// This slot was empty.
			continue
		}

		s.addKeyHaveCapacity(item.Key, item.Hash)
	}

	if s.Count != oldCount {
		panic("box2d: hash set lost items in growth")
	}
}

// ContainsKey reports whether the key is in the set. It corresponds to
// b2ContainsKey in src/table.c.
func (s *HashSet) ContainsKey(key uint64) bool {
	if key == 0 {
		panic("box2d: zero hash set key")
	}

	hash := KeyHash(key)
	index := s.findSlot(key, hash)
	return s.Items[index].Key == key
}

// AddKey inserts the key and reports whether it was already in the set.
// It corresponds to b2AddKey in src/table.c.
func (s *HashSet) AddKey(key uint64) bool {
	if key == 0 {
		panic("box2d: zero hash set key")
	}

	hash := KeyHash(key)
	// A zero hash would look like an empty slot.
	if hash == 0 {
		panic("box2d: zero hash")
	}

	index := s.findSlot(key, hash)
	if s.Items[index].Hash != 0 {
		// Already in the set.
		return true
	}

	if 2*s.Count >= len(s.Items) {
		s.grow()
	}

	s.addKeyHaveCapacity(key, hash)
	return false
}

// RemoveKey removes the key and repairs the probe chain behind it. It
// reports whether the key was found. It corresponds to b2RemoveKey in
// src/table.c.
func (s *HashSet) RemoveKey(key uint64) bool {
	hash := KeyHash(key)
	i := s.findSlot(key, hash)
	items := s.Items
	if items[i].Hash == 0 {
		// Not in the set.
		return false
	}

	// Mark slot i as unoccupied.
	items[i] = SetItem{}

	if s.Count == 0 {
		panic("box2d: hash set underflow")
	}
	s.Count--

	// Attempt to refill slot i from the chain that follows it.
	mask := len(items) - 1
	j := i
	for {
		j = (j + 1) & mask
		if items[j].Hash == 0 {
			break
		}

		// k is the home slot for the item at j.
		k := int(items[j].Hash) & mask

		// Keep the item at j when its home k lies cyclically in (i, j].
		if i <= j {
			if i < k && k <= j {
				continue
			}
		} else {
			if i < k || k <= j {
				continue
			}
		}

		// Move j into i and continue behind j.
		items[i] = items[j]
		items[j] = SetItem{}
		i = j
	}

	return true
}
