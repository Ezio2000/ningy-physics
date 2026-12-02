import { Vector2, Vector3 } from "@ningy/physics-math";
import type { HalfSpace2D, HalfSpace3D } from "./shapes.js";
import type { ConvexShape2D, ConvexShape3D } from "./convex.js";
import { closestOnTriangle } from "../d3/triangle.js";
function radialSegment(
  x: number,
  y: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): number {
  const dx = bx - ax,
    dy = by - ay,
    den = dx * dx + dy * dy,
    t = den ? Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / den)) : 0;
  return Math.hypot(x - ax - t * dx, y - ay - t * dy);
}
/** Signed distance in local coordinates. Negative values lie in the solid interior. */
export function signedDistance2D(shape: ConvexShape2D | HalfSpace2D, point: Vector2): number {
  const [px, py] = point;
  switch (shape.kind) {
    case "half-space":
      return Vector2.dot(shape.normal, point);
    case "circle":
      return Math.hypot(px, py) - shape.radius;
    case "box": {
      const x = Math.abs(px) - shape.halfExtents[0],
        y = Math.abs(py) - shape.halfExtents[1];
      return Math.hypot(Math.max(x, 0), Math.max(y, 0)) + Math.min(0, Math.max(x, y));
    }
    case "capsule":
      return Math.hypot(px, Math.max(0, Math.abs(py) - shape.halfSegment)) - shape.radius;
    case "polygon": {
      let min = Infinity,
        inside = true;
      for (let i = 0; i < shape.vertices.length; i++) {
        const a = shape.vertices[i]!,
          b = shape.vertices[(i + 1) % shape.vertices.length]!;
        if ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0]) < 0) inside = false;
        min = Math.min(min, radialSegment(px, py, ...a, ...b));
      }
      return inside ? -min : min;
    }
  }
}
export function signedDistance3D(shape: ConvexShape3D | HalfSpace3D, point: Vector3): number {
  const [px, py, pz] = point;
  switch (shape.kind) {
    case "half-space":
      return Vector3.dot(shape.normal, point);
    case "sphere":
      return Math.hypot(px, py, pz) - shape.radius;
    case "box": {
      const x = Math.abs(px) - shape.halfExtents[0],
        y = Math.abs(py) - shape.halfExtents[1],
        z = Math.abs(pz) - shape.halfExtents[2];
      return (
        Math.hypot(Math.max(x, 0), Math.max(y, 0), Math.max(z, 0)) + Math.min(0, Math.max(x, y, z))
      );
    }
    case "capsule":
      return Math.hypot(px, Math.max(0, Math.abs(py) - shape.halfSegment), pz) - shape.radius;
    case "cylinder": {
      const x = Math.hypot(px, pz) - shape.radius,
        y = Math.abs(py) - shape.halfHeight;
      return Math.hypot(Math.max(x, 0), Math.max(y, 0)) + Math.min(0, Math.max(x, y));
    }
    case "cone": {
      const d = Math.hypot(px, pz),
        h = shape.halfHeight,
        r = shape.radius,
        m = Math.min(radialSegment(d, py, 0, -h, r, -h), radialSegment(d, py, r, -h, 0, h));
      return py >= -h && py <= h && 2 * h * d <= r * (h - py) ? -m : m;
    }
    case "triangle":
      return Vector3.length(
        Vector3.subtract(point, closestOnTriangle(...shape.vertices, point).point),
      );
    case "polyhedron": {
      let min = Infinity,
        inside = true;
      for (let i = 0; i < shape.indices.length; i += 3) {
        const a = shape.vertices[shape.indices[i]!]!,
          b = shape.vertices[shape.indices[i + 1]!]!,
          c = shape.vertices[shape.indices[i + 2]!]!;
        if (
          Vector3.dot(
            Vector3.cross(Vector3.subtract(b, a), Vector3.subtract(c, a)),
            Vector3.subtract(point, a),
          ) > 0
        )
          inside = false;
        const d = Vector3.subtract(point, closestOnTriangle(a, b, c, point).point);
        min = Math.min(min, Vector3.dot(d, d));
      }
      return (inside ? -1 : 1) * Math.sqrt(min);
    }
  }
}
