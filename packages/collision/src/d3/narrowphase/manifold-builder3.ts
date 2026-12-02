import { Matrix3, Quaternion, Vector3 } from "@ningy/physics-math";

/** Points kept per manifold; four span a stable support polygon. */
export const MAX_MANIFOLD_POINTS = 4;

/** Candidates a generator may emit before reduction (box clipping yields up to eight). */
export const MAX_MANIFOLD_CANDIDATES = 16;

/** Indices kept by {@link ManifoldBuilder3.reduce}; module-private scratch. */
const KEEP = new Int32Array(4);

/** World pose of a shape as narrow-phase input: position, quaternion and its rotation matrix. */
export class Pose3 {
  readonly position = new Vector3();
  readonly rotation = new Quaternion();
  readonly matrix = new Matrix3();

  /** Loads row `row` of packed position (xyz) and orientation (xyzw) columns. */
  load(position: Float64Array, orientation: Float64Array, row: number): this {
    this.position.fromArray(position, row * 3);
    this.rotation.fromArray(orientation, row * 4);
    this.matrix.setFromQuaternion(this.rotation);
    return this;
  }
}

/**
 * Scratch output of contact generators. The normal points from shape A to
 * shape B. Each point stores its witness on A's surface, on B's surface,
 * the separation `(pB − pA)·n` (negative when penetrating) and a feature id
 * that stays the same while the same features touch, which drives warm
 * starting across steps.
 */
export class ManifoldBuilder3 {
  readonly normal = new Vector3();
  count = 0;
  readonly pointA = new Float64Array(3 * MAX_MANIFOLD_CANDIDATES);
  readonly pointB = new Float64Array(3 * MAX_MANIFOLD_CANDIDATES);
  readonly separation = new Float64Array(MAX_MANIFOLD_CANDIDATES);
  readonly id = new Uint32Array(MAX_MANIFOLD_CANDIDATES);

  reset(): void {
    this.count = 0;
  }

  add(
    ax: number,
    ay: number,
    az: number,
    bx: number,
    by: number,
    bz: number,
    separation: number,
    id: number,
  ): void {
    if (this.count === MAX_MANIFOLD_CANDIDATES) return;
    const i = this.count++;
    this.pointA[i * 3] = ax;
    this.pointA[i * 3 + 1] = ay;
    this.pointA[i * 3 + 2] = az;
    this.pointB[i * 3] = bx;
    this.pointB[i * 3 + 1] = by;
    this.pointB[i * 3 + 2] = bz;
    this.separation[i] = separation;
    this.id[i] = id >>> 0;
  }

  /** Swaps the roles of A and B (used when a generator ran with swapped shapes). */
  flip(): void {
    this.normal.negate();
    for (let k = 0; k < this.count * 3; k++) {
      const t = this.pointA[k]!;
      this.pointA[k] = this.pointB[k]!;
      this.pointB[k] = t;
    }
  }

  /**
   * Reduces to at most {@link MAX_MANIFOLD_POINTS}: the deepest point, the
   * point farthest from it, the point maximizing the triangle area with
   * those two, and the point farthest outside that triangle. This keeps the
   * deepest penetration and the largest support area, which is what
   * stacking stability depends on.
   */
  reduce(): void {
    if (this.count <= MAX_MANIFOLD_POINTS) return;
    const n = this.normal;
    let i0 = 0;
    for (let i = 1; i < this.count; i++) if (this.separation[i]! < this.separation[i0]!) i0 = i;
    let i1 = -1;
    let best = -1;
    for (let i = 0; i < this.count; i++) {
      const d = this.distanceSquared(i, i0);
      if (d > best) {
        best = d;
        i1 = i;
      }
    }
    let i2 = -1;
    best = -1;
    for (let i = 0; i < this.count; i++) {
      const area = Math.abs(this.signedArea(i0, i1, i, n));
      if (area > best) {
        best = area;
        i2 = i;
      }
    }
    // Orient the triangle counter-clockwise about n, then find the point
    // most outside any of its edges (most negative signed area).
    if (this.signedArea(i0, i1, i2, n) < 0) {
      const t = i1;
      i1 = i2;
      i2 = t;
    }
    let i3 = -1;
    best = 0;
    for (let i = 0; i < this.count; i++) {
      if (i === i0 || i === i1 || i === i2) continue;
      const outside = -Math.min(
        this.signedArea(i0, i1, i, n),
        this.signedArea(i1, i2, i, n),
        this.signedArea(i2, i0, i, n),
      );
      if (outside > best) {
        best = outside;
        i3 = i;
      }
    }
    KEEP[0] = i0;
    KEEP[1] = i1;
    KEEP[2] = i2;
    KEEP[3] = i3;
    const kept = i3 >= 0 ? 4 : 3;
    // Ascending order guarantees each copy reads a slot not yet overwritten.
    for (let a = 1; a < kept; a++) {
      const value = KEEP[a]!;
      let b = a - 1;
      while (b >= 0 && KEEP[b]! > value) {
        KEEP[b + 1] = KEEP[b]!;
        b--;
      }
      KEEP[b + 1] = value;
    }
    for (let k = 0; k < kept; k++) this.copyPoint(KEEP[k]!, k);
    this.count = kept;
  }

  private copyPoint(from: number, to: number): void {
    if (from === to) return;
    for (let k = 0; k < 3; k++) {
      this.pointA[to * 3 + k] = this.pointA[from * 3 + k]!;
      this.pointB[to * 3 + k] = this.pointB[from * 3 + k]!;
    }
    this.separation[to] = this.separation[from]!;
    this.id[to] = this.id[from]!;
  }

  private distanceSquared(i: number, j: number): number {
    const b = this.pointB;
    const dx = b[i * 3]! - b[j * 3]!;
    const dy = b[i * 3 + 1]! - b[j * 3 + 1]!;
    const dz = b[i * 3 + 2]! - b[j * 3 + 2]!;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Twice the signed area of triangle (i, j, k) projected onto the plane of `n`. */
  private signedArea(i: number, j: number, k: number, n: Vector3): number {
    const b = this.pointB;
    const ex = b[j * 3]! - b[i * 3]!;
    const ey = b[j * 3 + 1]! - b[i * 3 + 1]!;
    const ez = b[j * 3 + 2]! - b[i * 3 + 2]!;
    const fx = b[k * 3]! - b[i * 3]!;
    const fy = b[k * 3 + 1]! - b[i * 3 + 1]!;
    const fz = b[k * 3 + 2]! - b[i * 3 + 2]!;
    return n.x * (ey * fz - ez * fy) + n.y * (ez * fx - ex * fz) + n.z * (ex * fy - ey * fx);
  }
}
