import { positive, nonnegative } from "@ningy/physics-core";
import {
  checkVector,
  Matrix3,
  Symmetric3,
  Transform3D,
  unitQuaternion,
  type Vector3,
} from "@ningy/physics-math";
import { principalInertia } from "./inertia.js";

/** Inertia is about center in the same coordinates. Lengths are in meters, mass in kg. */
export interface MassProperties3D {
  readonly mass: number;
  readonly center: Vector3;
  readonly inertia: Symmetric3;
}
export interface MassPart3D {
  readonly properties: MassProperties3D;
  readonly transform: Transform3D;
}
const origin: Vector3 = [0, 0, 0];
function symmetric(m: Matrix3): Symmetric3 {
  return [m[0], m[4], m[8], m[1], m[2], m[5]];
}
function diagonal(
  mass: number,
  radial: number,
  axial: number,
  center: Vector3 = origin,
): MassProperties3D {
  return {
    mass: positive(mass, "mass"),
    center: [...center],
    inertia: [mass * radial, mass * axial, mass * radial, 0, 0, 0],
  };
}
/** Translate an inertia tensor from its center of mass to a parallel frame displaced by offset. */
export function parallelAxis3D(inertia: Symmetric3, mass: number, offset: Vector3): Symmetric3 {
  const [x, y, z] = offset;
  return [
    inertia[0] + mass * (y * y + z * z),
    inertia[1] + mass * (x * x + z * z),
    inertia[2] + mass * (x * x + y * y),
    inertia[3] - mass * x * y,
    inertia[4] - mass * x * z,
    inertia[5] - mass * y * z,
  ];
}
export function validateMassProperties(p: MassProperties3D): void {
  positive(p.mass, "mass");
  checkVector(p.center, 3, "center of mass");
  principalInertia(p.inertia);
}
/** Shapes of revolution use local +Y. Cone endpoints are at ±height/2 with the apex at +height/2. */
export const MassProperties3D = {
  box(halfExtents: Vector3, mass: number): MassProperties3D {
    checkVector(halfExtents, 3, "half extents");
    for (const v of halfExtents) positive(v, "half extent");
    positive(mass, "mass");
    const [x, y, z] = halfExtents;
    return {
      mass,
      center: [0, 0, 0],
      inertia: [
        (mass * (y * y + z * z)) / 3,
        (mass * (x * x + z * z)) / 3,
        (mass * (x * x + y * y)) / 3,
        0,
        0,
        0,
      ],
    };
  },
  sphere(radius: number, mass: number): MassProperties3D {
    positive(radius, "radius");
    const k = 0.4 * radius * radius;
    return diagonal(mass, k, k);
  },
  cylinder(radius: number, height: number, mass: number): MassProperties3D {
    positive(radius, "radius");
    positive(height, "height");
    return diagonal(mass, (3 * radius ** 2 + height ** 2) / 12, radius ** 2 / 2);
  },
  cone(radius: number, height: number, mass: number): MassProperties3D {
    positive(radius, "radius");
    positive(height, "height");
    return diagonal(mass, (3 * radius ** 2) / 20 + (3 * height ** 2) / 80, (3 * radius ** 2) / 10, [
      0,
      -height / 4,
      0,
    ]);
  },
  capsule(radius: number, halfSegment: number, mass: number): MassProperties3D {
    positive(radius, "radius");
    nonnegative(halfSegment, "half segment");
    const h = halfSegment,
      r = radius,
      cylinderFraction = h / (h + (2 * r) / 3),
      sphereFraction = 1 - cylinderFraction;
    return diagonal(
      mass,
      cylinderFraction * ((r * r) / 4 + (h * h) / 3) +
        sphereFraction * (0.4 * r * r + h * h + 0.75 * h * r),
      (cylinderFraction * r * r) / 2 + sphereFraction * 0.4 * r * r,
    );
  },
  /** Parallel-axis composition around a nearby reference keeps translated assemblies numerically stable. */
  combine(parts: readonly MassPart3D[]): MassProperties3D {
    if (!parts.length) throw new RangeError("An assembly requires at least one part");
    const transformed = parts.map(({ properties: p, transform: t }) => {
      validateMassProperties(p);
      checkVector(t.position, 3, "part position");
      const rigid = { position: t.position, orientation: unitQuaternion(t.orientation) },
        matrix = Transform3D.matrix(rigid),
        r: Matrix3 = [
          matrix[0],
          matrix[1],
          matrix[2],
          matrix[4],
          matrix[5],
          matrix[6],
          matrix[8],
          matrix[9],
          matrix[10],
        ];
      return {
        mass: p.mass,
        center: Transform3D.point(rigid, p.center),
        inertia: symmetric(
          Matrix3.multiply(Matrix3.multiply(r, Symmetric3.matrix(p.inertia)), Matrix3.transpose(r)),
        ),
      };
    });
    const reference = transformed[0]!.center;
    let mass = 0,
      x = 0,
      y = 0,
      z = 0;
    for (const p of transformed) {
      mass += p.mass;
      x += p.mass * (p.center[0] - reference[0]);
      y += p.mass * (p.center[1] - reference[1]);
      z += p.mass * (p.center[2] - reference[2]);
    }
    const offset: Vector3 = [x / mass, y / mass, z / mass],
      center: Vector3 = [
        reference[0] + offset[0],
        reference[1] + offset[1],
        reference[2] + offset[2],
      ],
      sum = [0, 0, 0, 0, 0, 0];
    for (const p of transformed) {
      const shifted = parallelAxis3D(p.inertia, p.mass, [
        p.center[0] - reference[0] - offset[0],
        p.center[1] - reference[1] - offset[1],
        p.center[2] - reference[2] - offset[2],
      ]);
      for (let k = 0; k < 6; k++) sum[k] = sum[k]! + shifted[k]!;
    }
    return { mass, center, inertia: sum as unknown as Symmetric3 };
  },
};
