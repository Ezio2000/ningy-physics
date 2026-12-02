# @ningy/physics-ecs

## 0.1.0-rc.1

### Patch Changes

- cf68c0f: Run body-specific continuous collision, grouped failures and worker completion on hosts with ES2019 standard libraries. Store manifold and distance-constraint endpoint keys in unsigned integer columns while retaining the binary archive format.
- Updated dependencies [cf68c0f]
  - @ningy/physics-core@0.1.0-rc.1
  - @ningy/physics-memory@0.1.0-rc.1

## 0.1.0-rc.0

### Minor Changes

- e777d4b: Ship the initial Ningy Physics engine across 21 independent ESM packages. It includes planar and spatial rigid bodies, convex and mesh collision, continuous detection, constraint solvers, articulated bodies, characters and vehicles, coupled particle, soft-body and fluid simulation, hierarchical configuration, portable snapshots, diagnostics and optional JavaScript, WebAssembly, SIMD and worker computation.

### Patch Changes

- Updated dependencies [e777d4b]
  - @ningy/physics-core@0.1.0-rc.0
  - @ningy/physics-memory@0.1.0-rc.0
