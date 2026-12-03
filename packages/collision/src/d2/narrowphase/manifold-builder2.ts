import { Vector2 } from "@ningy/physics-math";

/** Points per 2D manifold: two span a stable support segment. */
export const MAX_MANIFOLD_POINTS2 = 2;

/** World pose of a 2D shape: position and rotation `(cos, sin)`. */
export class Pose2 {
  readonly position = new Vector2();
  cos = 1;
  sin = 0;

  /** Loads row `row` of packed position (xy) and rotation (cos, sin) columns. */
  load(position: Float64Array, rotation: Float64Array, row: number): this {
    this.position.set(position[row * 2]!, position[row * 2 + 1]!);
    this.cos = rotation[row * 2]!;
    this.sin = rotation[row * 2 + 1]!;
    return this;
  }
}

/**
 * Scratch output of 2D contact generators; same conventions as the 3D
 * builder: normal from A to B, witnesses on each surface, separation
 * `(pB − pA)·n`, stable feature ids.
 */
export class ManifoldBuilder2 {
  readonly normal = new Vector2();
  count = 0;
  readonly pointA = new Float64Array(2 * MAX_MANIFOLD_POINTS2);
  readonly pointB = new Float64Array(2 * MAX_MANIFOLD_POINTS2);
  readonly separation = new Float64Array(MAX_MANIFOLD_POINTS2);
  readonly id = new Uint32Array(MAX_MANIFOLD_POINTS2);

  reset(): void {
    this.count = 0;
  }

  add(ax: number, ay: number, bx: number, by: number, separation: number, id: number): void {
    if (this.count === MAX_MANIFOLD_POINTS2) return;
    const i = this.count++;
    this.pointA[i * 2] = ax;
    this.pointA[i * 2 + 1] = ay;
    this.pointB[i * 2] = bx;
    this.pointB[i * 2 + 1] = by;
    this.separation[i] = separation;
    this.id[i] = id >>> 0;
  }

  flip(): void {
    this.normal.negate();
    for (let k = 0; k < this.count * 2; k++) {
      const t = this.pointA[k]!;
      this.pointA[k] = this.pointB[k]!;
      this.pointB[k] = t;
    }
  }

  /** Generators never exceed two points in 2D. */
  reduce(): void {}
}
