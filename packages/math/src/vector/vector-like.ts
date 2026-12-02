/** Structural 2D vector accepted wherever a value is only read. */
export interface Vector2Like {
  readonly x: number;
  readonly y: number;
}

/** Structural 3D vector accepted wherever a value is only read. */
export interface Vector3Like {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

/** Structural quaternion `(x, y, z, w)` with scalar part `w`. */
export interface QuaternionLike {
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly w: number;
}
