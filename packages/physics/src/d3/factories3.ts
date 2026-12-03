import { BoxShape, CapsuleShape, ConvexHullShape, SphereShape } from "@ningy/physics-collision";
import {
  PhysicsWorld3D,
  type Vector3Input,
  type WorldOptions3,
  toVector3,
} from "@ningy/physics-world";

/** Creates a 3D physics world (world factory). */
export function createWorld3D(options: WorldOptions3 = {}): PhysicsWorld3D {
  return new PhysicsWorld3D(options);
}

/**
 * Shape factory. Shapes are immutable flyweights: create one per distinct
 * geometry and share it between colliders.
 */
export const Shapes3D = Object.freeze({
  sphere(radius: number): SphereShape {
    return new SphereShape(radius);
  },
  /** Box from half extents given as `[x, y, z]`, `{ x, y, z }` or three numbers. */
  box(halfExtents: Vector3Input | number, y?: number, z?: number): BoxShape {
    const h =
      typeof halfExtents === "number"
        ? toVector3([halfExtents, y ?? halfExtents, z ?? halfExtents], "halfExtents")
        : toVector3(halfExtents, "halfExtents");
    return new BoxShape(h);
  },
  /** Capsule along the local Y axis: `halfHeight` of the core segment, `radius` of the caps. */
  capsule(halfHeight: number, radius: number): CapsuleShape {
    return new CapsuleShape(halfHeight, radius);
  },
  /** Convex hull of points given as `[x, y, z]` tuples or `{ x, y, z }` objects. */
  convexHull(points: readonly Vector3Input[]): ConvexHullShape {
    return new ConvexHullShape(points.map((p, i) => toVector3(p, `points[${i}]`)));
  },
});
