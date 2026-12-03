import { integer } from "@ningy/physics-core";
import {
  Vector3,
  Transform3D,
  checkVector,
  unitQuaternion,
  writeQuaternionAxes,
} from "@ningy/physics-math";
import { support3D, type ConvexShape3D } from "../shared/convex.js";
import { aabb3D, type Aabb } from "../shared/spatial/aabb.js";
import { StaticBvh } from "../shared/spatial/bvh.js";
import type { TriangleMesh } from "./mesh.js";
import type { HeightField } from "./heightfield.js";
export type SurfaceGeometry = TriangleMesh | HeightField;
export type LeafGeometry3D = ConvexShape3D | SurfaceGeometry;
export interface CompoundChild {
  readonly shape: LeafGeometry3D | CompoundGeometry3D;
  readonly transform?: Transform3D;
  readonly layer?: number;
  readonly mask?: number;
}
export interface CompoundLeaf {
  readonly shape: LeafGeometry3D;
  readonly transform: Transform3D;
  readonly layer: number;
  readonly mask: number;
}
export const identity3D: Transform3D = Object.freeze({
  position: Object.freeze([0, 0, 0] as const),
  orientation: Object.freeze([0, 0, 0, 1] as const),
});
export function transformedBounds(b: Aabb, pose: Transform3D): Aabb {
  const h: Vector3 = [(b.maxX - b.minX) / 2, (b.maxY - b.minY) / 2, (b.maxZ - b.minZ) / 2],
    center = Transform3D.point(pose, [b.minX + h[0], b.minY + h[1], b.minZ + h[2]]),
    r = new Float64Array(9);
  writeQuaternionAxes(...pose.orientation, r);
  const size: Vector3 = [0, 1, 2].map(
    (i) => Math.abs(r[i]!) * h[0] + Math.abs(r[i + 3]!) * h[1] + Math.abs(r[i + 6]!) * h[2],
  ) as unknown as Vector3;
  return aabb3D(Vector3.subtract(center, size), Vector3.add(center, size));
}
export function localBounds3D(shape: LeafGeometry3D): Aabb {
  if (shape.kind === "mesh" || shape.kind === "heightfield") return shape.bounds;
  return aabb3D(
    [
      support3D(shape, [-1, 0, 0])[0],
      support3D(shape, [0, -1, 0])[1],
      support3D(shape, [0, 0, -1])[2],
    ],
    [
      support3D(shape, [1, 0, 0])[0],
      support3D(shape, [0, 1, 0])[1],
      support3D(shape, [0, 0, 1])[2],
    ],
  );
}
/** Immutable composite with nested local transforms flattened into stable leaf ids and a shared BVH. */
export class CompoundGeometry3D {
  readonly kind = "compound";
  readonly leaves: readonly CompoundLeaf[];
  readonly bounds: Aabb;
  private readonly tree: StaticBvh;
  constructor(children: readonly CompoundChild[]) {
    if (!children.length) throw new RangeError("Compound shape needs a child");
    const leaves: CompoundLeaf[] = [];
    for (const child of children) {
      const t = child.transform ?? identity3D;
      checkVector(t.position, 3, "subshape position");
      const transform: Transform3D = {
        position: Object.freeze([...t.position] as [number, number, number]),
        orientation: Object.freeze(unitQuaternion(t.orientation)),
      };
      const layer = integer(child.layer ?? 0xffffffff, 0, 0xffffffff, "subshape layer"),
        mask = integer(child.mask ?? 0xffffffff, 0, 0xffffffff, "subshape mask");
      if (child.shape.kind === "compound")
        for (const leaf of child.shape.leaves) {
          const frame = Transform3D.compose(transform, leaf.transform);
          leaves.push({
            shape: leaf.shape,
            transform: frame,
            layer: (layer & leaf.layer) >>> 0,
            mask: (mask & leaf.mask) >>> 0,
          });
        }
      else leaves.push({ shape: child.shape, transform, layer, mask });
    }
    this.leaves = Object.freeze(
      leaves.map((l) =>
        Object.freeze({
          ...l,
          transform: Object.freeze({
            position: Object.freeze(l.transform.position),
            orientation: Object.freeze(l.transform.orientation),
          }),
        }),
      ),
    );
    this.tree = new StaticBvh(
      this.leaves.map((l) => transformedBounds(localBounds3D(l.shape), l.transform)),
    );
    this.bounds = Object.freeze(this.tree.bounds!);
  }
  nodes(visit: (bounds: Aabb, leaf: boolean) => void): void {
    this.tree.nodes(visit);
  }
  query(bounds: Aabb, visit: (id: number, leaf: CompoundLeaf) => void | boolean): void {
    this.tree.query(bounds, (i) => visit(i, this.leaves[i]!));
  }
}
