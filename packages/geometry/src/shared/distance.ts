import { Vector2, Vector3 } from "@ningy/physics-math";
import type { Shape2D, Shape3D } from "./shapes.js";

/** Signed distance in the shape's local coordinates. Negative values lie inside. */
export function signedDistance2D(shape: Shape2D, point: Vector2): number {
  if (shape.kind === "box") {
    const x = Math.abs(point[0]) - shape.halfExtents[0],
      y = Math.abs(point[1]) - shape.halfExtents[1];
    return Math.hypot(Math.max(x, 0), Math.max(y, 0)) + Math.min(0, Math.max(x, y));
  }
  return shape.kind === "circle"
    ? Math.hypot(...point) - shape.radius
    : Vector2.dot(shape.normal, point);
}
export function signedDistance3D(shape: Shape3D, point: Vector3): number {
  if (shape.kind === "box") {
    const x = Math.abs(point[0]) - shape.halfExtents[0],
      y = Math.abs(point[1]) - shape.halfExtents[1],
      z = Math.abs(point[2]) - shape.halfExtents[2];
    return (
      Math.hypot(Math.max(x, 0), Math.max(y, 0), Math.max(z, 0)) + Math.min(0, Math.max(x, y, z))
    );
  }
  return shape.kind === "sphere"
    ? Math.hypot(...point) - shape.radius
    : Vector3.dot(shape.normal, point);
}
