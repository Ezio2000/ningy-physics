import { StrictMath } from "@ningy/physics-core";
import { Vector2, type Vector2Like } from "@ningy/physics-math";

/** Planar mass, centroid and rotational inertia about the centroid (local frame). */
export class MassProperties2 {
  mass = 0;
  readonly center = new Vector2();
  inertia = 0;
}

/** Solid disc: I = m r² / 2. */
export function circleMassProperties(
  radius: number,
  density: number,
  out: MassProperties2,
): MassProperties2 {
  out.mass = density * Math.PI * radius * radius;
  out.center.setZero();
  out.inertia = 0.5 * out.mass * radius * radius;
  return out;
}

/**
 * Solid convex polygon with counter-clockwise vertices, by a triangle fan
 * around the first vertex (keeping the integration local improves precision
 * for polygons far from the origin). Each triangle (o, e1, e2) contributes
 * area D/2 with D = e1 × e2 and polar second moment
 * D/12 (e1·e1 + e1·e2 + e2·e2) about o.
 */
export function polygonMassProperties(
  vertices: readonly Vector2Like[],
  density: number,
  out: MassProperties2,
): MassProperties2 {
  const origin = vertices[0];
  if (origin === undefined || vertices.length < 3) {
    throw new RangeError("Polygon needs at least three vertices");
  }
  let area = 0;
  let cx = 0;
  let cy = 0;
  let polar = 0;
  for (let i = 1; i + 1 < vertices.length; i++) {
    const e1x = vertices[i]!.x - origin.x;
    const e1y = vertices[i]!.y - origin.y;
    const e2x = vertices[i + 1]!.x - origin.x;
    const e2y = vertices[i + 1]!.y - origin.y;
    const d = e1x * e2y - e1y * e2x;
    const triangleArea = 0.5 * d;
    area += triangleArea;
    cx += (triangleArea * (e1x + e2x)) / 3;
    cy += (triangleArea * (e1y + e2y)) / 3;
    polar += (d / 12) * (e1x * e1x + e1y * e1y + e1x * e2x + e1y * e2y + e2x * e2x + e2y * e2y);
  }
  if (area <= 0) throw new RangeError("Polygon must have positive counter-clockwise area");
  cx /= area;
  cy /= area;
  out.mass = density * area;
  out.center.set(origin.x + cx, origin.y + cy);
  out.inertia = density * polar - out.mass * (cx * cx + cy * cy);
  return out;
}

/**
 * Stadium (2D capsule) along local Y: a 2r × 2h rectangle plus two half
 * discs whose centroids lie 4r/(3π) from their flat edges.
 */
export function capsule2MassProperties(
  halfHeight: number,
  radius: number,
  density: number,
  out: MassProperties2,
): MassProperties2 {
  const rectangleMass = density * 4 * radius * halfHeight;
  const discMass = density * Math.PI * radius * radius;
  const rectangleInertia =
    (rectangleMass * (4 * radius * radius + 4 * halfHeight * halfHeight)) / 12;
  // Half disc: I about its centroid = m r²/2 − m c², c = 4r/(3π); shifted to h + c.
  const c = (4 * radius) / (3 * Math.PI);
  const halfDiscMass = 0.5 * discMass;
  const halfDiscInertia =
    halfDiscMass * (0.5 * radius * radius - c * c) +
    halfDiscMass * StrictMath.powInt(halfHeight + c, 2);
  out.mass = rectangleMass + discMass;
  out.center.setZero();
  out.inertia = rectangleInertia + 2 * halfDiscInertia;
  return out;
}
