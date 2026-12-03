import { CapsuleShape2, CircleShape2, PolygonShape2 } from "@ningy/physics-collision";
import { ValidationError } from "@ningy/physics-core";
import {
  PhysicsWorld2D,
  type Vector2Input,
  type WorldOptions2,
  toVector2,
} from "@ningy/physics-world";

/** Creates a 2D physics world (world factory). */
export function createWorld2D(options: WorldOptions2 = {}): PhysicsWorld2D {
  return new PhysicsWorld2D(options);
}

/**
 * 2D shape factory. Shapes are immutable flyweights: create one per
 * distinct geometry and share it between colliders.
 */
export const Shapes2D = Object.freeze({
  circle(radius: number): CircleShape2 {
    return new CircleShape2(radius);
  },
  /** Box from half extents given as `[x, y]`, `{ x, y }` or one or two numbers. */
  box(halfExtents: Vector2Input | number, halfHeight?: number): PolygonShape2 {
    const h =
      typeof halfExtents === "number"
        ? toVector2([halfExtents, halfHeight ?? halfExtents], "halfExtents")
        : toVector2(halfExtents, "halfExtents");
    return PolygonShape2.box(h.x, h.y);
  },
  /** Convex hull of 3–8 points in the collider frame. */
  polygon(points: readonly Vector2Input[]): PolygonShape2 {
    if (!Array.isArray(points)) throw new ValidationError("points", "expected an array");
    return new PolygonShape2(points.map((p, i) => toVector2(p, `points[${i}]`)));
  },
  /** Capsule along the local Y axis: `halfHeight` of the core segment, `radius` of the caps. */
  capsule(halfHeight: number, radius: number): CapsuleShape2 {
    return new CapsuleShape2(halfHeight, radius);
  },
});
