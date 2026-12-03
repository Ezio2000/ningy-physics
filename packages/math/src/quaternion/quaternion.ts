import { StrictMath } from "@ningy/physics-core";
import { EPSILON } from "../scalar/scalar.js";
import type { QuaternionLike, Vector3Like } from "../vector/vector-like.js";

/**
 * Mutable quaternion `w + xi + yj + zk`. Rotations use unit quaternions and
 * compose right to left: `a * b` applies `b` first.
 */
export class Quaternion implements QuaternionLike {
  constructor(
    public x = 0,
    public y = 0,
    public z = 0,
    public w = 1,
  ) {}

  set(x: number, y: number, z: number, w: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
    return this;
  }

  copy(q: QuaternionLike): this {
    return this.set(q.x, q.y, q.z, q.w);
  }

  clone(): Quaternion {
    return new Quaternion(this.x, this.y, this.z, this.w);
  }

  identity(): this {
    return this.set(0, 0, 0, 1);
  }

  /** Rotation of `angle` radians about unit vector `axis`. */
  setFromAxisAngle(axis: Vector3Like, angle: number): this {
    const half = angle * 0.5;
    const s = StrictMath.sin(half);
    return this.set(axis.x * s, axis.y * s, axis.z * s, StrictMath.cos(half));
  }

  /**
   * Shortest-arc rotation taking unit vector `from` onto unit vector `to`.
   * Antiparallel inputs rotate by π about an axis perpendicular to `from`.
   */
  setFromUnitVectors(from: Vector3Like, to: Vector3Like): this {
    const r = from.x * to.x + from.y * to.y + from.z * to.z + 1;
    if (r < EPSILON) {
      if (Math.abs(from.x) > Math.abs(from.z)) this.set(-from.y, from.x, 0, 0);
      else this.set(0, -from.z, from.y, 0);
    } else {
      this.set(
        from.y * to.z - from.z * to.y,
        from.z * to.x - from.x * to.z,
        from.x * to.y - from.y * to.x,
        r,
      );
    }
    return this.normalize();
  }

  /** Rotation from intrinsic Z-Y-X (yaw, pitch, roll) Euler angles in radians. */
  setFromEuler(roll: number, pitch: number, yaw: number): this {
    const cr = StrictMath.cos(roll * 0.5);
    const sr = StrictMath.sin(roll * 0.5);
    const cp = StrictMath.cos(pitch * 0.5);
    const sp = StrictMath.sin(pitch * 0.5);
    const cy = StrictMath.cos(yaw * 0.5);
    const sy = StrictMath.sin(yaw * 0.5);
    return this.set(
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
      cr * cp * cy + sr * sp * sy,
    );
  }

  /** `this = a * b` (Hamilton product); safe when `this` aliases an operand. */
  multiplyQuaternions(a: QuaternionLike, b: QuaternionLike): this {
    return this.set(
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    );
  }

  /** `this = this * q`. */
  multiply(q: QuaternionLike): this {
    return this.multiplyQuaternions(this, q);
  }

  /** `this = q * this`. */
  premultiply(q: QuaternionLike): this {
    return this.multiplyQuaternions(q, this);
  }

  conjugate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }

  dot(q: QuaternionLike): number {
    return this.x * q.x + this.y * q.y + this.z * q.z + this.w * q.w;
  }

  length(): number {
    return Math.sqrt(this.dot(this));
  }

  /** Scales to unit length; a zero quaternion becomes the identity. */
  normalize(): this {
    const length = this.length();
    if (length < EPSILON) return this.identity();
    const inverse = 1 / length;
    return this.set(this.x * inverse, this.y * inverse, this.z * inverse, this.w * inverse);
  }

  /**
   * First-order update for angular velocity `omega` (world frame) over `dt`:
   * q ← normalize(q + ½·dt·(ω, 0)·q). Matches the exponential map to O(dt²)
   * and is the standard choice for semi-implicit rigid body integration.
   */
  integrate(omega: Vector3Like, dt: number): this {
    const hx = omega.x * dt * 0.5;
    const hy = omega.y * dt * 0.5;
    const hz = omega.z * dt * 0.5;
    const { x, y, z, w } = this;
    this.x = x + hx * w + hy * z - hz * y;
    this.y = y + hy * w + hz * x - hx * z;
    this.z = z + hz * w + hx * y - hy * x;
    this.w = w - hx * x - hy * y - hz * z;
    return this.normalize();
  }

  /** Spherical linear interpolation along the shorter arc. */
  slerp(target: QuaternionLike, t: number): this {
    let cosTheta = this.dot(target);
    let tx = target.x;
    let ty = target.y;
    let tz = target.z;
    let tw = target.w;
    if (cosTheta < 0) {
      cosTheta = -cosTheta;
      tx = -tx;
      ty = -ty;
      tz = -tz;
      tw = -tw;
    }
    let a: number;
    let b: number;
    if (cosTheta > 1 - 1e-6) {
      // Nearly parallel: linear interpolation avoids dividing by sin θ ≈ 0.
      a = 1 - t;
      b = t;
    } else {
      const theta = StrictMath.acos(cosTheta);
      const sinTheta = StrictMath.sin(theta);
      a = StrictMath.sin((1 - t) * theta) / sinTheta;
      b = StrictMath.sin(t * theta) / sinTheta;
    }
    this.set(a * this.x + b * tx, a * this.y + b * ty, a * this.z + b * tz, a * this.w + b * tw);
    return this.normalize();
  }

  /** Rotation angle in [0, π] of a unit quaternion. */
  angle(): number {
    return 2 * StrictMath.acos(Math.min(1, Math.abs(this.w)));
  }

  /** True when both represent the same rotation within `tolerance` (q and -q are equal). */
  equalsRotation(q: QuaternionLike, tolerance = 0): boolean {
    return 1 - Math.abs(this.dot(q)) <= tolerance;
  }

  fromArray(array: ArrayLike<number>, offset = 0): this {
    return this.set(array[offset]!, array[offset + 1]!, array[offset + 2]!, array[offset + 3]!);
  }

  toArray(array: { [index: number]: number }, offset = 0): void {
    array[offset] = this.x;
    array[offset + 1] = this.y;
    array[offset + 2] = this.z;
    array[offset + 3] = this.w;
  }
}
