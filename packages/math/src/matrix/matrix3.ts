import type { QuaternionLike, Vector3Like } from "../vector/vector-like.js";
import type { Vector3 } from "../vector/vector3.js";

/**
 * Mutable 3×3 matrix with named elements `m{row}{column}`. Named fields avoid
 * an array allocation per matrix and give engines a single stable hidden
 * class. Array conversion uses row-major order.
 */
export class Matrix3 {
  constructor(
    public m00 = 1,
    public m01 = 0,
    public m02 = 0,
    public m10 = 0,
    public m11 = 1,
    public m12 = 0,
    public m20 = 0,
    public m21 = 0,
    public m22 = 1,
  ) {}

  set(
    m00: number,
    m01: number,
    m02: number,
    m10: number,
    m11: number,
    m12: number,
    m20: number,
    m21: number,
    m22: number,
  ): this {
    this.m00 = m00;
    this.m01 = m01;
    this.m02 = m02;
    this.m10 = m10;
    this.m11 = m11;
    this.m12 = m12;
    this.m20 = m20;
    this.m21 = m21;
    this.m22 = m22;
    return this;
  }

  copy(m: Matrix3): this {
    return this.set(m.m00, m.m01, m.m02, m.m10, m.m11, m.m12, m.m20, m.m21, m.m22);
  }

  clone(): Matrix3 {
    return new Matrix3().copy(this);
  }

  identity(): this {
    return this.set(1, 0, 0, 0, 1, 0, 0, 0, 1);
  }

  setZero(): this {
    return this.set(0, 0, 0, 0, 0, 0, 0, 0, 0);
  }

  setDiagonal(x: number, y: number, z: number): this {
    return this.set(x, 0, 0, 0, y, 0, 0, 0, z);
  }

  /** Skew-symmetric cross-product matrix: `[v]× u = v × u`. */
  setSkew(v: Vector3Like): this {
    return this.set(0, -v.z, v.y, v.z, 0, -v.x, -v.y, v.x, 0);
  }

  /** Rotation matrix of unit quaternion `q`. */
  setFromQuaternion(q: QuaternionLike): this {
    const { x, y, z, w } = q;
    const x2 = x + x;
    const y2 = y + y;
    const z2 = z + z;
    const xx = x * x2;
    const xy = x * y2;
    const xz = x * z2;
    const yy = y * y2;
    const yz = y * z2;
    const zz = z * z2;
    const wx = w * x2;
    const wy = w * y2;
    const wz = w * z2;
    return this.set(
      1 - (yy + zz),
      xy - wz,
      xz + wy,
      xy + wz,
      1 - (xx + zz),
      yz - wx,
      xz - wy,
      yz + wx,
      1 - (xx + yy),
    );
  }

  /** `this = a * b`; safe when `this` aliases an operand. */
  multiplyMatrices(a: Matrix3, b: Matrix3): this {
    return this.set(
      a.m00 * b.m00 + a.m01 * b.m10 + a.m02 * b.m20,
      a.m00 * b.m01 + a.m01 * b.m11 + a.m02 * b.m21,
      a.m00 * b.m02 + a.m01 * b.m12 + a.m02 * b.m22,
      a.m10 * b.m00 + a.m11 * b.m10 + a.m12 * b.m20,
      a.m10 * b.m01 + a.m11 * b.m11 + a.m12 * b.m21,
      a.m10 * b.m02 + a.m11 * b.m12 + a.m12 * b.m22,
      a.m20 * b.m00 + a.m21 * b.m10 + a.m22 * b.m20,
      a.m20 * b.m01 + a.m21 * b.m11 + a.m22 * b.m21,
      a.m20 * b.m02 + a.m21 * b.m12 + a.m22 * b.m22,
    );
  }

  multiply(m: Matrix3): this {
    return this.multiplyMatrices(this, m);
  }

  premultiply(m: Matrix3): this {
    return this.multiplyMatrices(m, this);
  }

  add(m: Matrix3): this {
    return this.set(
      this.m00 + m.m00,
      this.m01 + m.m01,
      this.m02 + m.m02,
      this.m10 + m.m10,
      this.m11 + m.m11,
      this.m12 + m.m12,
      this.m20 + m.m20,
      this.m21 + m.m21,
      this.m22 + m.m22,
    );
  }

  scale(s: number): this {
    return this.set(
      this.m00 * s,
      this.m01 * s,
      this.m02 * s,
      this.m10 * s,
      this.m11 * s,
      this.m12 * s,
      this.m20 * s,
      this.m21 * s,
      this.m22 * s,
    );
  }

  transpose(): this {
    return this.set(
      this.m00,
      this.m10,
      this.m20,
      this.m01,
      this.m11,
      this.m21,
      this.m02,
      this.m12,
      this.m22,
    );
  }

  determinant(): number {
    return (
      this.m00 * (this.m11 * this.m22 - this.m12 * this.m21) -
      this.m01 * (this.m10 * this.m22 - this.m12 * this.m20) +
      this.m02 * (this.m10 * this.m21 - this.m11 * this.m20)
    );
  }

  /**
   * Inverts in place via the adjugate. Returns false and leaves the matrix
   * unchanged when |det| ≤ `singularTolerance`; callers decide how a singular
   * matrix is handled (e.g. a zero inverse inertia for locked axes).
   */
  invert(singularTolerance = 0): boolean {
    const { m00, m01, m02, m10, m11, m12, m20, m21, m22 } = this;
    const c00 = m11 * m22 - m12 * m21;
    const c01 = m12 * m20 - m10 * m22;
    const c02 = m10 * m21 - m11 * m20;
    const det = m00 * c00 + m01 * c01 + m02 * c02;
    if (Math.abs(det) <= singularTolerance) return false;
    const inv = 1 / det;
    this.set(
      c00 * inv,
      (m02 * m21 - m01 * m22) * inv,
      (m01 * m12 - m02 * m11) * inv,
      c01 * inv,
      (m00 * m22 - m02 * m20) * inv,
      (m02 * m10 - m00 * m12) * inv,
      c02 * inv,
      (m01 * m20 - m00 * m21) * inv,
      (m00 * m11 - m01 * m10) * inv,
    );
    return true;
  }

  /** `out = this * v`; `out` may alias `v`. */
  transformVector(v: Vector3Like, out: Vector3): Vector3 {
    return out.set(
      this.m00 * v.x + this.m01 * v.y + this.m02 * v.z,
      this.m10 * v.x + this.m11 * v.y + this.m12 * v.z,
      this.m20 * v.x + this.m21 * v.y + this.m22 * v.z,
    );
  }

  /** `out = thisᵀ * v`; `out` may alias `v`. */
  transformVectorTransposed(v: Vector3Like, out: Vector3): Vector3 {
    return out.set(
      this.m00 * v.x + this.m10 * v.y + this.m20 * v.z,
      this.m01 * v.x + this.m11 * v.y + this.m21 * v.z,
      this.m02 * v.x + this.m12 * v.y + this.m22 * v.z,
    );
  }

  /**
   * Similarity transform `this = R * this * Rᵀ`, which expresses a body-frame
   * tensor (e.g. inertia) in the frame rotated by `R`.
   */
  rotateTensor(r: Matrix3): this {
    const t = SCRATCH.copy(r).transpose();
    return this.premultiply(r).multiply(t);
  }

  /** Column `index` (0–2) into `out`. */
  getColumn(index: number, out: Vector3): Vector3 {
    return index === 0
      ? out.set(this.m00, this.m10, this.m20)
      : index === 1
        ? out.set(this.m01, this.m11, this.m21)
        : out.set(this.m02, this.m12, this.m22);
  }

  equals(m: Matrix3, tolerance = 0): boolean {
    return (
      Math.abs(this.m00 - m.m00) <= tolerance &&
      Math.abs(this.m01 - m.m01) <= tolerance &&
      Math.abs(this.m02 - m.m02) <= tolerance &&
      Math.abs(this.m10 - m.m10) <= tolerance &&
      Math.abs(this.m11 - m.m11) <= tolerance &&
      Math.abs(this.m12 - m.m12) <= tolerance &&
      Math.abs(this.m20 - m.m20) <= tolerance &&
      Math.abs(this.m21 - m.m21) <= tolerance &&
      Math.abs(this.m22 - m.m22) <= tolerance
    );
  }

  /** Reads nine row-major elements. */
  fromArray(a: ArrayLike<number>, offset = 0): this {
    return this.set(
      a[offset]!,
      a[offset + 1]!,
      a[offset + 2]!,
      a[offset + 3]!,
      a[offset + 4]!,
      a[offset + 5]!,
      a[offset + 6]!,
      a[offset + 7]!,
      a[offset + 8]!,
    );
  }

  /** Writes nine row-major elements. */
  toArray(a: { [index: number]: number }, offset = 0): void {
    a[offset] = this.m00;
    a[offset + 1] = this.m01;
    a[offset + 2] = this.m02;
    a[offset + 3] = this.m10;
    a[offset + 4] = this.m11;
    a[offset + 5] = this.m12;
    a[offset + 6] = this.m20;
    a[offset + 7] = this.m21;
    a[offset + 8] = this.m22;
  }
}

/** Module-private temporary for {@link Matrix3.rotateTensor}; never escapes a call. */
const SCRATCH = new Matrix3();
