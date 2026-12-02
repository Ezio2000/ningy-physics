import { EPSILON_SQUARED } from "../scalar/scalar.js";
import type { QuaternionLike, Vector3Like } from "./vector-like.js";

/**
 * Mutable 3D vector. Methods write into `this` and return it, so temporaries
 * can be preallocated and reused in hot code. Query methods do not mutate.
 */
export class Vector3 implements Vector3Like {
  constructor(
    public x = 0,
    public y = 0,
    public z = 0,
  ) {}

  set(x: number, y: number, z: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  copy(v: Vector3Like): this {
    this.x = v.x;
    this.y = v.y;
    this.z = v.z;
    return this;
  }

  clone(): Vector3 {
    return new Vector3(this.x, this.y, this.z);
  }

  setZero(): this {
    this.x = 0;
    this.y = 0;
    this.z = 0;
    return this;
  }

  add(v: Vector3Like): this {
    this.x += v.x;
    this.y += v.y;
    this.z += v.z;
    return this;
  }

  sub(v: Vector3Like): this {
    this.x -= v.x;
    this.y -= v.y;
    this.z -= v.z;
    return this;
  }

  addVectors(a: Vector3Like, b: Vector3Like): this {
    this.x = a.x + b.x;
    this.y = a.y + b.y;
    this.z = a.z + b.z;
    return this;
  }

  subVectors(a: Vector3Like, b: Vector3Like): this {
    this.x = a.x - b.x;
    this.y = a.y - b.y;
    this.z = a.z - b.z;
    return this;
  }

  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    this.z *= s;
    return this;
  }

  /** `this += v * s`. */
  addScaled(v: Vector3Like, s: number): this {
    this.x += v.x * s;
    this.y += v.y * s;
    this.z += v.z * s;
    return this;
  }

  /** Component-wise product. */
  multiply(v: Vector3Like): this {
    this.x *= v.x;
    this.y *= v.y;
    this.z *= v.z;
    return this;
  }

  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }

  abs(): this {
    this.x = Math.abs(this.x);
    this.y = Math.abs(this.y);
    this.z = Math.abs(this.z);
    return this;
  }

  min(v: Vector3Like): this {
    this.x = Math.min(this.x, v.x);
    this.y = Math.min(this.y, v.y);
    this.z = Math.min(this.z, v.z);
    return this;
  }

  max(v: Vector3Like): this {
    this.x = Math.max(this.x, v.x);
    this.y = Math.max(this.y, v.y);
    this.z = Math.max(this.z, v.z);
    return this;
  }

  /** `this = a × b`; safe when `this` aliases `a` or `b`. */
  crossVectors(a: Vector3Like, b: Vector3Like): this {
    const x = a.y * b.z - a.z * b.y;
    const y = a.z * b.x - a.x * b.z;
    const z = a.x * b.y - a.y * b.x;
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  dot(v: Vector3Like): number {
    return this.x * v.x + this.y * v.y + this.z * v.z;
  }

  lengthSquared(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z;
  }

  length(): number {
    return Math.sqrt(this.lengthSquared());
  }

  distanceSquared(v: Vector3Like): number {
    const dx = this.x - v.x;
    const dy = this.y - v.y;
    const dz = this.z - v.z;
    return dx * dx + dy * dy + dz * dz;
  }

  distance(v: Vector3Like): number {
    return Math.sqrt(this.distanceSquared(v));
  }

  /** Scales to unit length and returns the previous length; a near-zero vector is left unchanged. */
  normalize(): number {
    const lengthSquared = this.lengthSquared();
    if (lengthSquared <= EPSILON_SQUARED) return 0;
    const length = Math.sqrt(lengthSquared);
    const inverse = 1 / length;
    this.x *= inverse;
    this.y *= inverse;
    this.z *= inverse;
    return length;
  }

  lerp(target: Vector3Like, t: number): this {
    this.x += (target.x - this.x) * t;
    this.y += (target.y - this.y) * t;
    this.z += (target.z - this.z) * t;
    return this;
  }

  /**
   * Rotates by unit quaternion `q`: v' = v + 2w(u×v) + 2u×(u×v) with u the
   * vector part. Costs two cross products instead of a full q v q*.
   */
  applyQuaternion(q: QuaternionLike): this {
    return this.rotate(q.x, q.y, q.z, q.w);
  }

  /** Rotates by the inverse (conjugate) of unit quaternion `q`. */
  applyQuaternionInverse(q: QuaternionLike): this {
    return this.rotate(-q.x, -q.y, -q.z, q.w);
  }

  /** Index of the component with the largest magnitude (0, 1 or 2). */
  maxAxis(): number {
    const ax = Math.abs(this.x);
    const ay = Math.abs(this.y);
    const az = Math.abs(this.z);
    return ax >= ay ? (ax >= az ? 0 : 2) : ay >= az ? 1 : 2;
  }

  getComponent(axis: number): number {
    return axis === 0 ? this.x : axis === 1 ? this.y : this.z;
  }

  setComponent(axis: number, value: number): this {
    if (axis === 0) this.x = value;
    else if (axis === 1) this.y = value;
    else this.z = value;
    return this;
  }

  private rotate(qx: number, qy: number, qz: number, qw: number): this {
    const { x, y, z } = this;
    const tx = 2 * (qy * z - qz * y);
    const ty = 2 * (qz * x - qx * z);
    const tz = 2 * (qx * y - qy * x);
    this.x = x + qw * tx + qy * tz - qz * ty;
    this.y = y + qw * ty + qz * tx - qx * tz;
    this.z = z + qw * tz + qx * ty - qy * tx;
    return this;
  }

  equals(v: Vector3Like, tolerance = 0): boolean {
    return (
      Math.abs(this.x - v.x) <= tolerance &&
      Math.abs(this.y - v.y) <= tolerance &&
      Math.abs(this.z - v.z) <= tolerance
    );
  }

  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.x = array[offset]!;
    this.y = array[offset + 1]!;
    this.z = array[offset + 2]!;
    return this;
  }

  toArray(array: { [index: number]: number }, offset = 0): void {
    array[offset] = this.x;
    array[offset + 1] = this.y;
    array[offset + 2] = this.z;
  }
}

/**
 * Completes unit vector `n` to a right-handed orthonormal basis `(t1, t2, n)`.
 *
 * Branchless construction of Duff et al., "Building an Orthonormal Basis,
 * Revisited" (JCGT 2017). It is continuous except across n.z = 0⁻ and has no
 * singular direction, unlike cross products with a fixed axis.
 */
export function orthonormalBasis(n: Vector3Like, t1: Vector3, t2: Vector3): void {
  const sign = n.z >= 0 ? 1 : -1;
  const a = -1 / (sign + n.z);
  const b = n.x * n.y * a;
  t1.set(1 + sign * n.x * n.x * a, sign * b, -sign * n.x);
  t2.set(b, sign + n.y * n.y * a, -n.y);
}
