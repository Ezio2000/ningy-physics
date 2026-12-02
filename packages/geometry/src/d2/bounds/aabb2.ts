import { Vector2, type Vector2Like } from "@ningy/physics-math";

/** Axis-aligned 2D box `[min, max]`; empty when `min > max`. */
export class Aabb2 {
  readonly min = new Vector2(Infinity, Infinity);
  readonly max = new Vector2(-Infinity, -Infinity);

  set(min: Vector2Like, max: Vector2Like): this {
    this.min.copy(min);
    this.max.copy(max);
    return this;
  }

  makeEmpty(): this {
    this.min.set(Infinity, Infinity);
    this.max.set(-Infinity, -Infinity);
    return this;
  }

  isEmpty(): boolean {
    return this.max.x < this.min.x || this.max.y < this.min.y;
  }

  expandByPoint(p: Vector2Like): this {
    this.min.set(Math.min(this.min.x, p.x), Math.min(this.min.y, p.y));
    this.max.set(Math.max(this.max.x, p.x), Math.max(this.max.y, p.y));
    return this;
  }

  expandByScalar(margin: number): this {
    this.min.set(this.min.x - margin, this.min.y - margin);
    this.max.set(this.max.x + margin, this.max.y + margin);
    return this;
  }

  union(box: Aabb2): this {
    return this.expandByPoint(box.min).expandByPoint(box.max);
  }

  overlaps(box: Aabb2): boolean {
    return (
      this.min.x <= box.max.x &&
      this.max.x >= box.min.x &&
      this.min.y <= box.max.y &&
      this.max.y >= box.min.y
    );
  }

  containsPoint(p: Vector2Like): boolean {
    return p.x >= this.min.x && p.x <= this.max.x && p.y >= this.min.y && p.y <= this.max.y;
  }

  /** Perimeter, the 2D analogue of the surface area heuristic cost. */
  perimeter(): number {
    return 2 * (this.max.x - this.min.x + (this.max.y - this.min.y));
  }
}
