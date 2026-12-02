import { positive } from "@ningy/physics-core";
import { checkVector, type Vector2 } from "@ningy/physics-math";
export interface MassProperties2D {
  readonly mass: number;
  readonly center: Vector2;
  readonly inertia: number;
}
export const MassProperties2D = {
  circle(radius: number, mass: number): MassProperties2D {
    positive(radius, "radius");
    positive(mass, "mass");
    return { mass, center: [0, 0], inertia: (mass * radius * radius) / 2 };
  },
  box(halfExtents: Vector2, mass: number): MassProperties2D {
    checkVector(halfExtents, 2, "half extents");
    const [x, y] = halfExtents;
    positive(x, "half width");
    positive(y, "half height");
    positive(mass, "mass");
    return { mass, center: [0, 0], inertia: (mass * (x * x + y * y)) / 3 };
  },
  /** Signed triangle integration for a simple boundary in either winding, with uniform area density. */
  polygon(vertices: readonly Vector2[], density: number): MassProperties2D {
    positive(density, "density");
    if (vertices.length < 3) throw new RangeError("A polygon requires three vertices");
    for (const p of vertices) checkVector(p, 2, "vertex");
    const [rx, ry] = vertices[0]!;
    let area2 = 0,
      cx = 0,
      cy = 0,
      moment = 0;
    for (let i = 0, j = vertices.length - 1; i < vertices.length; j = i++) {
      const a = vertices[j]!,
        b = vertices[i]!,
        x = a[0] - rx,
        y = a[1] - ry,
        u = b[0] - rx,
        v = b[1] - ry,
        cross = x * v - u * y;
      area2 += cross;
      cx += cross * (x + u);
      cy += cross * (y + v);
      moment += cross * (x * x + x * u + u * u + y * y + y * v + v * v);
    }
    if (!Number.isFinite(area2) || area2 === 0) throw new RangeError("Degenerate polygon");
    cx /= 3 * area2;
    cy /= 3 * area2;
    const mass = (Math.abs(area2) * density) / 2;
    return {
      mass,
      center: [rx + cx, ry + cy],
      inertia: positive(mass * (moment / (6 * area2) - cx * cx - cy * cy), "polar inertia"),
    };
  },
};
