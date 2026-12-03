import { StrictMath } from "@ningy/physics-core";
import type { Vector2Like } from "../vector/vector-like.js";
import type { Vector2 } from "../vector/vector2.js";

/**
 * Planar rotation stored as `(cos θ, sin θ)`. Composition and application
 * need no trigonometry, and renormalization after integration keeps the
 * pair on the unit circle.
 */
export class Rotation2 {
  constructor(
    public c = 1,
    public s = 0,
  ) {}

  setAngle(angle: number): this {
    this.c = StrictMath.cos(angle);
    this.s = StrictMath.sin(angle);
    return this;
  }

  copy(r: Rotation2): this {
    this.c = r.c;
    this.s = r.s;
    return this;
  }

  identity(): this {
    this.c = 1;
    this.s = 0;
    return this;
  }

  angle(): number {
    return StrictMath.atan2(this.s, this.c);
  }

  /** `this = a ∘ b` (apply `b` then `a`). */
  multiplyRotations(a: Rotation2, b: Rotation2): this {
    const c = a.c * b.c - a.s * b.s;
    const s = a.s * b.c + a.c * b.s;
    this.c = c;
    this.s = s;
    return this;
  }

  /**
   * Advances by angular velocity `omega` over `dt` with the first-order
   * update q ← normalize(q + dt·ω·q⊥), the planar analogue of quaternion
   * integration.
   */
  integrate(omega: number, dt: number): this {
    const h = omega * dt;
    const c = this.c - h * this.s;
    const s = this.s + h * this.c;
    const inverseLength = 1 / StrictMath.hypot(c, s);
    this.c = c * inverseLength;
    this.s = s * inverseLength;
    return this;
  }

  rotate(v: Vector2Like, out: Vector2): Vector2 {
    return out.set(this.c * v.x - this.s * v.y, this.s * v.x + this.c * v.y);
  }

  inverseRotate(v: Vector2Like, out: Vector2): Vector2 {
    return out.set(this.c * v.x + this.s * v.y, -this.s * v.x + this.c * v.y);
  }
}
