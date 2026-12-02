import { Vector2, Vector3 } from "@ningy/physics-math";
import type { Shape2D, Shape3D } from "./shapes.js";

/** Signed distance in the shape's local coordinates. Negative values lie inside. */
export function signedDistance2D(shape: Shape2D, point: Vector2): number {
  return shape.kind === "circle"
    ? Math.hypot(...point) - shape.radius
    : Vector2.dot(shape.normal, point);
}
export function signedDistance3D(shape: Shape3D, point: Vector3): number {
  return shape.kind === "sphere"
    ? Math.hypot(...point) - shape.radius
    : Vector3.dot(shape.normal, point);
}
