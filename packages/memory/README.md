# @ningy/physics-memory

`Float64Columns` exposes direct structure-of-arrays fields for rigid and particle kernels. `NumericStorage` supports mixed integer and floating fields in SoA, compact AoS and AoSoA layouts with a configurable growth factor and byte budget. Acquire new field descriptors after growth. `ChunkStorage` keeps previous chunk buffers stable and compacts rows across chunk boundaries.

`LinearAllocator` returns aligned offsets. `ArenaAllocator` owns scratch views and supports nested lifetimes. `BlockAllocator` coalesces individually released ranges. `ObjectPool` and `BufferPool` expose lease and reuse statistics.

`IndexedFloat64Columns` stores its named index fields in unsigned 32-bit columns alongside double-precision physical values. Both layouts use the same little-endian Float64 archive representation. Loading checks that every saved index is representable before writing to the buffer.
