import type {
  CompoundGeometry3D,
  SpatialGeometry,
  LeafGeometry3D,
  TriangleSurface,
} from "@ningy/physics-geometry";
import { Vector3, type Transform3D, type Symmetric3 } from "@ningy/physics-math";
import { MassProperties3D } from "./mass.js";
import { unitShapeMass3D } from "../shared/shape-mass.js";
const identity: Transform3D = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
function shellMass(surface: TriangleSurface): MassProperties3D {
  const parts: Array<{ properties: MassProperties3D; transform: Transform3D }> = [];
  for (let id = 0; id < surface.triangleCount; id++) {
    const vertices = surface.triangle(id),
      mass =
        Vector3.length(
          Vector3.cross(
            Vector3.subtract(vertices[1], vertices[0]),
            Vector3.subtract(vertices[2], vertices[0]),
          ),
        ) / 2;
    const p = unitShapeMass3D({ kind: "triangle", vertices });
    parts.push({
      properties: { ...p, mass, inertia: p.inertia.map((x) => x * mass) as unknown as Symmetric3 },
      transform: identity,
    });
  }
  return MassProperties3D.combine(parts);
}
function unscaled(shape: LeafGeometry3D): MassProperties3D {
  if (shape.kind === "mesh" || shape.kind === "heightfield") return shellMass(shape);
  const props = unitShapeMass3D(shape);
  let mass: number;
  switch (shape.kind) {
    case "sphere":
      mass = (4 * Math.PI * shape.radius ** 3) / 3;
      break;
    case "box":
      mass = 8 * shape.halfExtents[0] * shape.halfExtents[1] * shape.halfExtents[2];
      break;
    case "capsule":
      mass = Math.PI * shape.radius ** 2 * (2 * shape.halfSegment + (4 * shape.radius) / 3);
      break;
    case "cylinder":
    case "cone":
      mass = (Math.PI * shape.radius ** 2 * 2 * shape.halfHeight) / (shape.kind === "cone" ? 3 : 1);
      break;
    case "triangle": {
      const v = shape.vertices;
      mass =
        Vector3.length(Vector3.cross(Vector3.subtract(v[1], v[0]), Vector3.subtract(v[2], v[0]))) /
        2;
      break;
    }
    case "polyhedron": {
      const v = shape.vertices,
        ref = v[0]!;
      mass = 0;
      for (let i = 0; i < shape.indices.length; i += 3)
        mass +=
          Vector3.dot(
            Vector3.subtract(v[shape.indices[i]!]!, ref),
            Vector3.cross(
              Vector3.subtract(v[shape.indices[i + 1]!]!, ref),
              Vector3.subtract(v[shape.indices[i + 2]!]!, ref),
            ),
          ) / 6;
      mass = Math.abs(mass);
      break;
    }
  }
  return {
    mass,
    center: props.center,
    inertia: props.inertia.map((x) => x * mass) as unknown as Symmetric3,
  };
}
/** Equal volume density for solids and equal area density for triangle shells, normalized to unit total mass. */
export function unitAggregateMass(
  shape: CompoundGeometry3D | Extract<SpatialGeometry, { kind: "mesh" | "heightfield" }>,
): MassProperties3D {
  const props =
    shape.kind === "compound"
      ? MassProperties3D.combine(
          shape.leaves.map((l) => ({ properties: unscaled(l.shape), transform: l.transform })),
        )
      : shellMass(shape);
  return {
    mass: 1,
    center: props.center,
    inertia: props.inertia.map((n) => n / props.mass) as unknown as Symmetric3,
  };
}

/** Volume for solids and surface area for triangle shells. */
export function massAtUnitDensity3D(shape: SpatialGeometry): number {
  return shape.kind === "compound"
    ? shape.leaves.reduce((sum, l) => sum + unscaled(l.shape).mass, 0)
    : unscaled(shape).mass;
}
