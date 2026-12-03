/**
 * Body columns that constraint kernels read and write. `RigidBodyStore3`
 * columns satisfy this structurally; the indirection keeps the solver
 * independent of how bodies are stored. Positions are centres of mass and
 * symmetric tensors are packed `xx, yy, zz, xy, xz, yz`.
 */
export interface SolverBodyColumns3 {
  readonly position: Float64Array;
  readonly orientation: Float64Array;
  readonly linearVelocity: Float64Array;
  readonly angularVelocity: Float64Array;
  readonly inverseMass: Float64Array;
  readonly inverseInertiaWorld: Float64Array;
}

/** 2D body columns read and written by planar constraint kernels; `RigidBodyStore2` columns satisfy it. */
export interface SolverBodyColumns2 {
  readonly position: Float64Array;
  readonly rotation: Float64Array;
  readonly linearVelocity: Float64Array;
  readonly angularVelocity: Float64Array;
  readonly inverseMass: Float64Array;
  readonly inverseInertia: Float64Array;
}
