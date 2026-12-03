import { StrictMath } from "@ningy/physics-core";
import type { Vector2Like } from "../vector/vector-like.js";
import type { Vector2 } from "../vector/vector2.js";

/** Mutable 2×2 matrix with named elements `m{row}{column}`. */
export class Matrix2 {
  constructor(
    public m00 = 1,
    public m01 = 0,
    public m10 = 0,
    public m11 = 1,
  ) {}

  set(m00: number, m01: number, m10: number, m11: number): this {
    this.m00 = m00;
    this.m01 = m01;
    this.m10 = m10;
    this.m11 = m11;
    return this;
  }

  copy(m: Matrix2): this {
    return this.set(m.m00, m.m01, m.m10, m.m11);
  }

  identity(): this {
    return this.set(1, 0, 0, 1);
  }

  /** Rotation by `angle` radians (counter-clockwise). */
  setRotation(angle: number): this {
    const c = StrictMath.cos(angle);
    const s = StrictMath.sin(angle);
    return this.set(c, -s, s, c);
  }

  multiplyMatrices(a: Matrix2, b: Matrix2): this {
    return this.set(
      a.m00 * b.m00 + a.m01 * b.m10,
      a.m00 * b.m01 + a.m01 * b.m11,
      a.m10 * b.m00 + a.m11 * b.m10,
      a.m10 * b.m01 + a.m11 * b.m11,
    );
  }

  determinant(): number {
    return this.m00 * this.m11 - this.m01 * this.m10;
  }

  /** Inverts in place; returns false and leaves the matrix unchanged when singular. */
  invert(singularTolerance = 0): boolean {
    const det = this.determinant();
    if (Math.abs(det) <= singularTolerance) return false;
    const inv = 1 / det;
    this.set(this.m11 * inv, -this.m01 * inv, -this.m10 * inv, this.m00 * inv);
    return true;
  }

  /**
   * Solves `this * x = b` by Cramer's rule without modifying the matrix.
   * Returns false when singular, leaving `out` unchanged.
   */
  solve(b: Vector2Like, out: Vector2, singularTolerance = 0): boolean {
    const det = this.determinant();
    if (Math.abs(det) <= singularTolerance) return false;
    const inv = 1 / det;
    out.set(inv * (this.m11 * b.x - this.m01 * b.y), inv * (this.m00 * b.y - this.m10 * b.x));
    return true;
  }

  transformVector(v: Vector2Like, out: Vector2): Vector2 {
    return out.set(this.m00 * v.x + this.m01 * v.y, this.m10 * v.x + this.m11 * v.y);
  }
}
