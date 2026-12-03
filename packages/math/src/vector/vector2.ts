import { StrictMath } from "@ningy/physics-core";
import { EPSILON_SQUARED } from "../scalar/scalar.js";
import type { Vector2Like } from "./vector-like.js";

/**
 * Mutable 2D vector. Methods write into `this` and return it, so temporaries
 * can be preallocated and reused in hot code. Query methods do not mutate.
 */
export class Vector2 implements Vector2Like {
  constructor(
    public x = 0,
    public y = 0,
  ) {}

  set(x: number, y: number): this {
    this.x = x;
    this.y = y;
    return this;
  }

  copy(v: Vector2Like): this {
    this.x = v.x;
    this.y = v.y;
    return this;
  }

  clone(): Vector2 {
    return new Vector2(this.x, this.y);
  }

  setZero(): this {
    this.x = 0;
    this.y = 0;
    return this;
  }

  add(v: Vector2Like): this {
    this.x += v.x;
    this.y += v.y;
    return this;
  }

  sub(v: Vector2Like): this {
    this.x -= v.x;
    this.y -= v.y;
    return this;
  }

  addVectors(a: Vector2Like, b: Vector2Like): this {
    this.x = a.x + b.x;
    this.y = a.y + b.y;
    return this;
  }

  subVectors(a: Vector2Like, b: Vector2Like): this {
    this.x = a.x - b.x;
    this.y = a.y - b.y;
    return this;
  }

  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    return this;
  }

  /** `this += v * s`. */
  addScaled(v: Vector2Like, s: number): this {
    this.x += v.x * s;
    this.y += v.y * s;
    return this;
  }

  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    return this;
  }

  /** Counter-clockwise perpendicular `(-y, x)`. */
  perp(): this {
    const x = this.x;
    this.x = -this.y;
    this.y = x;
    return this;
  }

  dot(v: Vector2Like): number {
    return this.x * v.x + this.y * v.y;
  }

  /** Scalar z-component of the 3D cross product `this × v`. */
  cross(v: Vector2Like): number {
    return this.x * v.y - this.y * v.x;
  }

  lengthSquared(): number {
    return this.x * this.x + this.y * this.y;
  }

  length(): number {
    return Math.sqrt(this.x * this.x + this.y * this.y);
  }

  distance(v: Vector2Like): number {
    return StrictMath.hypot(this.x - v.x, this.y - v.y);
  }

  /** Scales to unit length and returns the previous length; a near-zero vector is left unchanged. */
  normalize(): number {
    const lengthSquared = this.lengthSquared();
    if (lengthSquared <= EPSILON_SQUARED) return 0;
    const length = Math.sqrt(lengthSquared);
    this.x /= length;
    this.y /= length;
    return length;
  }

  lerp(target: Vector2Like, t: number): this {
    this.x += (target.x - this.x) * t;
    this.y += (target.y - this.y) * t;
    return this;
  }

  equals(v: Vector2Like, tolerance = 0): boolean {
    return Math.abs(this.x - v.x) <= tolerance && Math.abs(this.y - v.y) <= tolerance;
  }

  fromArray(array: ArrayLike<number>, offset = 0): this {
    this.x = array[offset]!;
    this.y = array[offset + 1]!;
    return this;
  }

  toArray(array: { [index: number]: number }, offset = 0): void {
    array[offset] = this.x;
    array[offset + 1] = this.y;
  }
}

/** Scalar cross product `a × b` of 2D vectors. */
export function cross2(a: Vector2Like, b: Vector2Like): number {
  return a.x * b.y - a.y * b.x;
}
