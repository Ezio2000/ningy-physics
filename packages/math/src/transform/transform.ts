import { Quaternion } from "../quaternion/quaternion.js";
import { Rotation2 } from "../rotation/rotation2.js";
import type { Vector2Like, Vector3Like } from "../vector/vector-like.js";
import { Vector2 } from "../vector/vector2.js";
import { Vector3 } from "../vector/vector3.js";

/** Rigid 3D transform `x ↦ R x + p` (rotation then translation). */
export class Transform3 {
  readonly position = new Vector3();
  readonly rotation = new Quaternion();

  copy(t: Transform3): this {
    this.position.copy(t.position);
    this.rotation.copy(t.rotation);
    return this;
  }

  identity(): this {
    this.position.setZero();
    this.rotation.identity();
    return this;
  }

  /** Maps a local point to the parent frame. `out` may alias `p`. */
  transformPoint(p: Vector3Like, out: Vector3): Vector3 {
    return out.copy(p).applyQuaternion(this.rotation).add(this.position);
  }

  /** Maps a parent-frame point to the local frame. `out` may alias `p`. */
  inverseTransformPoint(p: Vector3Like, out: Vector3): Vector3 {
    return out.copy(p).sub(this.position).applyQuaternionInverse(this.rotation);
  }

  /** `this = a ∘ b`: applies `b` first, then `a`. Safe when `this` aliases `a` or `b`. */
  multiplyTransforms(a: Transform3, b: Transform3): this {
    const ax = a.position.x;
    const ay = a.position.y;
    const az = a.position.z;
    const p = this.position.copy(b.position).applyQuaternion(a.rotation);
    p.set(p.x + ax, p.y + ay, p.z + az);
    this.rotation.multiplyQuaternions(a.rotation, b.rotation);
    return this;
  }

  /** Replaces this transform with its inverse. */
  invert(): this {
    this.rotation.conjugate();
    this.position.applyQuaternion(this.rotation).negate();
    return this;
  }
}

/** Rigid 2D transform `x ↦ R x + p`. */
export class Transform2 {
  readonly position = new Vector2();
  readonly rotation = new Rotation2();

  copy(t: Transform2): this {
    this.position.copy(t.position);
    this.rotation.copy(t.rotation);
    return this;
  }

  identity(): this {
    this.position.setZero();
    this.rotation.identity();
    return this;
  }

  transformPoint(p: Vector2Like, out: Vector2): Vector2 {
    return this.rotation.rotate(p, out).add(this.position);
  }

  inverseTransformPoint(p: Vector2Like, out: Vector2): Vector2 {
    out.set(p.x - this.position.x, p.y - this.position.y);
    return this.rotation.inverseRotate(out, out);
  }

  /** `this = a ∘ b`. Safe when `this` aliases `a` or `b`. */
  multiplyTransforms(a: Transform2, b: Transform2): this {
    const ax = a.position.x;
    const ay = a.position.y;
    const p = a.rotation.rotate(b.position, this.position);
    p.set(p.x + ax, p.y + ay);
    this.rotation.multiplyRotations(a.rotation, b.rotation);
    return this;
  }
}
