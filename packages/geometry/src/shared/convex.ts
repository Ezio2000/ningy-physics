import { positive, nonnegative } from "@ningy/physics-core";
import { Vector3, checkVector, type Vector2 } from "@ningy/physics-math";
import type { Circle, Sphere } from "./shapes.js";
import type { Box2D, Box3D } from "./oriented-box.js";
import type { ConvexPolygon } from "../d2/polygon.js";
import type { ConvexPolyhedron } from "../d3/hull.js";

export interface Capsule2D {
  readonly kind: "capsule";
  readonly radius: number;
  readonly halfSegment: number;
}
export interface Capsule3D {
  readonly kind: "capsule";
  readonly radius: number;
  readonly halfSegment: number;
}
export interface Cylinder {
  readonly kind: "cylinder";
  readonly radius: number;
  readonly halfHeight: number;
}
export interface Cone {
  readonly kind: "cone";
  readonly radius: number;
  readonly halfHeight: number;
}
export interface Triangle3D {
  readonly kind: "triangle";
  readonly vertices: readonly [Vector3, Vector3, Vector3];
}
export type ConvexShape2D = Circle | Box2D | Capsule2D | ConvexPolygon;
export type ConvexShape3D =
  Sphere | Box3D | Capsule3D | Cylinder | Cone | ConvexPolyhedron | Triangle3D;
export function capsule2D(radius: number, halfSegment: number): Capsule2D {
  return Object.freeze({
    kind: "capsule",
    radius: positive(radius, "radius"),
    halfSegment: nonnegative(halfSegment, "half segment"),
  });
}
export function capsule3D(radius: number, halfSegment: number): Capsule3D {
  return capsule2D(radius, halfSegment);
}
export function cylinder(radius: number, halfHeight: number): Cylinder {
  return Object.freeze({
    kind: "cylinder",
    radius: positive(radius, "radius"),
    halfHeight: positive(halfHeight, "half height"),
  });
}
export function cone(radius: number, halfHeight: number): Cone {
  return Object.freeze({
    kind: "cone",
    radius: positive(radius, "radius"),
    halfHeight: positive(halfHeight, "half height"),
  });
}
export function triangle3D(a: Vector3, b: Vector3, c: Vector3): Triangle3D {
  for (const p of [a, b, c]) checkVector(p, 3, "triangle vertex");
  if (Vector3.length(Vector3.cross(Vector3.subtract(b, a), Vector3.subtract(c, a))) === 0)
    throw new RangeError("Degenerate triangle");
  const vertices = Object.freeze([
    Object.freeze([...a]),
    Object.freeze([...b]),
    Object.freeze([...c]),
  ]) as Triangle3D["vertices"];
  return Object.freeze({ kind: "triangle", vertices });
}
export interface SupportPoint {
  x: number;
  y: number;
  z: number;
  feature: number;
}
export function supportPoint(): SupportPoint {
  return { x: 0, y: 0, z: 0, feature: 0 };
}
/** Farthest local point for a direction; vertex ids remain stable under a rigid transform. */
export function supportLocal(
  shape: ConvexShape2D | ConvexShape3D,
  x: number,
  y: number,
  z: number,
  out: SupportPoint,
): void {
  switch (shape.kind) {
    case "circle":
    case "sphere":
    case "capsule": {
      const r = shape.radius,
        n = Math.hypot(x, y, z);
      out.x = n ? (r * x) / n : r;
      out.y = n ? (r * y) / n : 0;
      out.z = n ? (r * z) / n : 0;
      out.feature = 0;
      if (shape.kind === "capsule") {
        out.y += y >= 0 ? shape.halfSegment : -shape.halfSegment;
        out.feature = y >= 0 ? 1 : 0;
      }
      return;
    }
    case "box": {
      const h = shape.halfExtents;
      out.x = x >= 0 ? h[0] : -h[0];
      out.y = y >= 0 ? h[1] : -h[1];
      out.z = (z >= 0 ? 1 : -1) * (h[2] ?? 0);
      out.feature = Number(x >= 0) + 2 * Number(y >= 0) + (h.length === 3 ? 4 * Number(z >= 0) : 0);
      return;
    }
    case "cone":
    case "cylinder": {
      const d = Math.hypot(x, z),
        tip = shape.kind === "cone" && 2 * y * shape.halfHeight >= d * shape.radius;
      out.x = tip ? 0 : d ? (shape.radius * x) / d : shape.radius;
      out.z = tip ? 0 : d ? (shape.radius * z) / d : 0;
      out.y = tip || (shape.kind === "cylinder" && y >= 0) ? shape.halfHeight : -shape.halfHeight;
      out.feature = out.y > 0 ? 1 : 0;
      return;
    }
    case "polyhedron":
    case "polygon":
    case "triangle": {
      let best = -Infinity,
        index = 0;
      for (let i = 0; i < shape.vertices.length; i++) {
        const v = shape.vertices[i]!,
          dot = x * v[0] + y * v[1] + z * (v[2] ?? 0);
        if (dot > best) {
          best = dot;
          index = i;
        }
      }
      const p = shape.vertices[index]!;
      out.x = p[0];
      out.y = p[1];
      out.z = p[2] ?? 0;
      out.feature = index;
      return;
    }
  }
}
export function support2D(shape: ConvexShape2D, dir: Vector2): Vector2 {
  const out = supportPoint();
  supportLocal(shape, dir[0], dir[1], 0, out);
  return [out.x, out.y];
}
export function support3D(shape: ConvexShape3D, dir: Vector3): Vector3 {
  const out = supportPoint();
  supportLocal(shape, ...dir, out);
  return [out.x, out.y, out.z];
}
export function supportRadius(shape: ConvexShape2D | ConvexShape3D): number {
  switch (shape.kind) {
    case "sphere":
    case "circle":
      return shape.radius;
    case "capsule":
      return shape.radius + shape.halfSegment;
    case "cone":
    case "cylinder":
      return Math.hypot(shape.radius, shape.halfHeight);
    case "box":
      return Math.hypot(...shape.halfExtents);
    default: {
      let r = 0;
      for (const p of shape.vertices) r = Math.max(r, Math.hypot(...p));
      return r;
    }
  }
}
