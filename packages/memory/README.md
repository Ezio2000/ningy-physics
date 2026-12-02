# @ningy/physics-memory

`Float64Columns` exposes direct structure-of-arrays fields for rigid and particle kernels. `NumericStorage` supports mixed integer and floating fields in SoA, compact AoS and AoSoA layouts with a configurable growth factor and byte budget. Acquire new field descriptors after growth. `ChunkStorage` keeps previous chunk buffers stable and compacts rows across chunk boundaries.

`LinearAllocator` returns aligned offsets. `ArenaAllocator` owns scratch views and supports nested lifetimes. `BlockAllocator` coalesces individually released ranges. `ObjectPool` and `BufferPool` expose lease and reuse statistics.
