package container

// IdPool hands out dense indices and takes them back. It is internal
// machinery: an application never sees an index, only an id from id.go.
type IdPool struct {
	FreeArray []int
	NextIndex int
}

// idPoolInitialCapacity mirrors the initial array size of the reference.
const idPoolInitialCapacity = 32

// CreateIdPool returns an empty pool.
func CreateIdPool() IdPool {
	return IdPool{FreeArray: make([]int, 0, idPoolInitialCapacity)}
}

// Destroy releases the pool and leaves it empty.
func (pool *IdPool) Destroy() {
	*pool = IdPool{}
}

// AllocId returns a free index, reusing the most recently freed one.
func (pool *IdPool) AllocId() int {
	count := len(pool.FreeArray)
	if count > 0 {
		id := pool.FreeArray[count-1]
		pool.FreeArray = pool.FreeArray[:count-1]
		return id
	}

	id := pool.NextIndex
	pool.NextIndex += 1
	return id
}

// FreeId returns an index to the pool. It panics on an index the pool never
// handed out, because that is a defect in the caller.
func (pool *IdPool) FreeId(id int) {
	if pool.NextIndex <= 0 {
		panic("box2d: free from an empty id pool")
	}
	if id < 0 || id >= pool.NextIndex {
		panic("box2d: free of an id outside the pool")
	}
	pool.FreeArray = append(pool.FreeArray, id)
}

// ByteCount returns the storage reserved by the free list. It corresponds
// to b2GetIdBytes in src/id_pool.h.
func (pool *IdPool) ByteCount() int {
	return SliceBytes(pool.FreeArray)
}

// IdCount returns how many indices are in use.
func (pool *IdPool) IdCount() int {
	return pool.NextIndex - len(pool.FreeArray)
}

// IdCapacity returns how many indices the pool has ever handed out.
func (pool *IdPool) IdCapacity() int {
	return pool.NextIndex
}

// IsFreeId reports whether the pool holds the index. It replaces an
// assertion of the reference and serves the validation build.
func (pool *IdPool) IsFreeId(id int) bool {
	for _, free := range pool.FreeArray {
		if free == id {
			return true
		}
	}
	return false
}

// IsUsedId reports whether the index is in use.
func (pool *IdPool) IsUsedId(id int) bool {
	return id >= 0 && id < pool.NextIndex && !pool.IsFreeId(id)
}
