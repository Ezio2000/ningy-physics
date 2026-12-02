import type { CompoundGeometry3D } from "../d3/compound.js";
import type { TriangleMesh } from "../d3/mesh.js";
import type { HeightField } from "../d3/heightfield.js";
import type { ConvexShape2D, ConvexShape3D } from "./convex.js";
import { Vector2, Vector3 } from "@ningy/physics-math";
export interface Circle {
  readonly kind: "circle";
  readonly radius: number;
}
export interface Sphere {
  readonly kind: "sphere";
  readonly radius: number;
}
export interface HalfSpace2D {
  readonly kind: "half-space";
  readonly normal: Vector2;
}
export interface HalfSpace3D {
  readonly kind: "half-space";
  readonly normal: Vector3;
}
export type Shape2D = ConvexShape2D | HalfSpace2D;
export type Shape3D = ConvexShape3D | HalfSpace3D | CompoundGeometry3D | TriangleMesh | HeightField;

function radiusOf(radius: number): number {
  if (!(radius > 0) || !Number.isFinite(radius))
    throw new RangeError("Radius must be finite and positive");
  return radius;
}
export function circle(radius: number): Circle {
  return Object.freeze({ kind: "circle", radius: radiusOf(radius) });
}
export function sphere(radius: number): Sphere {
  return Object.freeze({ kind: "sphere", radius: radiusOf(radius) });
}
/** The interior lies opposite the local outward normal. The body position lies on the plane. */
export function halfSpace2D(normal: Vector2): HalfSpace2D {
  return Object.freeze({ kind: "half-space", normal: Object.freeze(Vector2.normalize(normal)) });
}
export function halfSpace3D(normal: Vector3): HalfSpace3D {
  return Object.freeze({ kind: "half-space", normal: Object.freeze(Vector3.normalize(normal)) });
}
