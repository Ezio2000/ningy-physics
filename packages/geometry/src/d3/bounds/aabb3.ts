import { type Matrix3, Vector3, type Vector3Like } from "@ningy/physics-math";

/**
 * Axis-aligned bounding box `[min, max]`. An empty box has `min > max` on
 * every axis so that the first `expandByPoint` initializes it.
 */
export class Aabb3 {
  readonly min = new Vector3(Infinity, Infinity, Infinity);
  readonly max = new Vector3(-Infinity, -Infinity, -Infinity);

  set(min: Vector3Like, max: Vector3Like): this {
    this.min.copy(min);
    this.max.copy(max);
    return this;
  }

  copy(box: Aabb3): this {
    return this.set(box.min, box.max);
  }

  makeEmpty(): this {
    this.min.set(Infinity, Infinity, Infinity);
    this.max.set(-Infinity, -Infinity, -Infinity);
    return this;
  }

  isEmpty(): boolean {
    return this.max.x < this.min.x || this.max.y < this.min.y || this.max.z < this.min.z;
  }

  setFromCenterAndHalfExtents(center: Vector3Like, halfExtents: Vector3Like): this {
    this.min.set(center.x - halfExtents.x, center.y - halfExtents.y, center.z - halfExtents.z);
    this.max.set(center.x + halfExtents.x, center.y + halfExtents.y, center.z + halfExtents.z);
    return this;
  }

  /**
   * Bounds of a box with `halfExtents` rotated by `rotation` and centred at
   * `center`. The world half extent along axis i is Σⱼ |Rᵢⱼ| hⱼ, which is
   * exact for boxes (Arvo, Graphics Gems 1990).
   */
  setFromOrientedBox(center: Vector3Like, rotation: Matrix3, halfExtents: Vector3Like): this {
    const hx = halfExtents.x;
    const hy = halfExtents.y;
    const hz = halfExtents.z;
    const ex =
      Math.abs(rotation.m00) * hx + Math.abs(rotation.m01) * hy + Math.abs(rotation.m02) * hz;
    const ey =
      Math.abs(rotation.m10) * hx + Math.abs(rotation.m11) * hy + Math.abs(rotation.m12) * hz;
    const ez =
      Math.abs(rotation.m20) * hx + Math.abs(rotation.m21) * hy + Math.abs(rotation.m22) * hz;
    this.min.set(center.x - ex, center.y - ey, center.z - ez);
    this.max.set(center.x + ex, center.y + ey, center.z + ez);
    return this;
  }

  expandByPoint(p: Vector3Like): this {
    this.min.min(p);
    this.max.max(p);
    return this;
  }

  /** Grows every face outward by `margin` (may be negative for shrinking). */
  expandByScalar(margin: number): this {
    this.min.set(this.min.x - margin, this.min.y - margin, this.min.z - margin);
    this.max.set(this.max.x + margin, this.max.y + margin, this.max.z + margin);
    return this;
  }

  union(box: Aabb3): this {
    this.min.min(box.min);
    this.max.max(box.max);
    return this;
  }

  overlaps(box: Aabb3): boolean {
    return (
      this.min.x <= box.max.x &&
      this.max.x >= box.min.x &&
      this.min.y <= box.max.y &&
      this.max.y >= box.min.y &&
      this.min.z <= box.max.z &&
      this.max.z >= box.min.z
    );
  }

  containsPoint(p: Vector3Like): boolean {
    return (
      p.x >= this.min.x &&
      p.x <= this.max.x &&
      p.y >= this.min.y &&
      p.y <= this.max.y &&
      p.z >= this.min.z &&
      p.z <= this.max.z
    );
  }

  containsBox(box: Aabb3): boolean {
    return (
      box.min.x >= this.min.x &&
      box.max.x <= this.max.x &&
      box.min.y >= this.min.y &&
      box.max.y <= this.max.y &&
      box.min.z >= this.min.z &&
      box.max.z <= this.max.z
    );
  }

  getCenter(out: Vector3): Vector3 {
    return out.addVectors(this.min, this.max).scale(0.5);
  }

  getHalfExtents(out: Vector3): Vector3 {
    return out.subVectors(this.max, this.min).scale(0.5);
  }

  /** Surface area, the cost metric of the surface area heuristic in BVH building. */
  surfaceArea(): number {
    const dx = this.max.x - this.min.x;
    const dy = this.max.y - this.min.y;
    const dz = this.max.z - this.min.z;
    return 2 * (dx * dy + dy * dz + dz * dx);
  }
}
