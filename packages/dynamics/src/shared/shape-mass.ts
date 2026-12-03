import type { ConvexShape2D, ConvexShape3D } from "@ningy/physics-geometry";
import { Vector3, type Symmetric3, type Vector2 } from "@ningy/physics-math";
import { MassProperties2D } from "../d2/mass.js";
import { MassProperties3D } from "../d3/mass.js";
import { polyhedralMass } from "../d3/polyhedral-mass.js";
/** Shape mass properties about its local centroid, normalized to unit mass. */
export function unitShapeMass2D(shape: ConvexShape2D): MassProperties2D {
  switch (shape.kind) {
    case "circle":
      return MassProperties2D.circle(shape.radius, 1);
    case "box":
      return MassProperties2D.box(shape.halfExtents, 1);
    case "polygon": {
      const p = MassProperties2D.polygon(shape.vertices, 1);
      return { mass: 1, center: p.center, inertia: p.inertia / p.mass };
    }
    case "capsule": {
      const r = shape.radius,
        h = shape.halfSegment,
        f = (4 * h) / (4 * h + Math.PI * r);
      return {
        mass: 1,
        center: [0, 0] as Vector2,
        inertia:
          (f * (r * r + h * h)) / 3 + (1 - f) * ((r * r) / 2 + h * h + (8 * r * h) / (3 * Math.PI)),
      };
    }
  }
}
export function unitShapeMass3D(shape: ConvexShape3D): MassProperties3D {
  switch (shape.kind) {
    case "sphere":
      return MassProperties3D.sphere(shape.radius, 1);
    case "box":
      return MassProperties3D.box(shape.halfExtents, 1);
    case "capsule":
      return MassProperties3D.capsule(shape.radius, shape.halfSegment, 1);
    case "cone":
      return MassProperties3D.cone(shape.radius, shape.halfHeight * 2, 1);
    case "cylinder":
      return MassProperties3D.cylinder(shape.radius, shape.halfHeight * 2, 1);
    case "polyhedron": {
      const p = polyhedralMass(shape.vertices, shape.indices, 1);
      return {
        mass: 1,
        center: p.center,
        inertia: p.inertia.map((x) => x / p.mass) as unknown as Symmetric3,
      };
    }
    case "triangle": {
      const [a, b, c] = shape.vertices,
        center = Vector3.add(
          a,
          Vector3.scale(Vector3.add(Vector3.subtract(b, a), Vector3.subtract(c, a)), 1 / 3),
        ),
        cov = new Float64Array(6);
      for (const p of shape.vertices) {
        const [x, y, z] = Vector3.subtract(p, center);
        for (const [i, v] of [x * x, y * y, z * z, x * y, x * z, y * z].entries())
          cov[i] = cov[i]! + v / 12;
      }
      return {
        mass: 1,
        center,
        inertia: [
          cov[1]! + cov[2]!,
          cov[0]! + cov[2]!,
          cov[0]! + cov[1]!,
          -cov[3]!,
          -cov[4]!,
          -cov[5]!,
        ],
      };
    }
  }
}

/** Area in local length units squared. */
export function massAtUnitDensity2D(shape: ConvexShape2D): number {
  switch (shape.kind) {
    case "polygon":
      return MassProperties2D.polygon(shape.vertices, 1).mass;
    case "circle":
      return Math.PI * shape.radius ** 2;
    case "box":
      return 4 * shape.halfExtents[0] * shape.halfExtents[1];
    case "capsule":
      return 4 * shape.halfSegment * shape.radius + Math.PI * shape.radius ** 2;
  }
}
