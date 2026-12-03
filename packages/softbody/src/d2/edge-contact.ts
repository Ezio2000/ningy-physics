import { nonnegative } from "@ningy/physics-core";
import type { ParticleSystem2D } from "@ningy/physics-particles";
import type { SoftMesh2D } from "./soft-mesh.js";
/** Two-sided segment contact. Barycentric impulses preserve both linear and angular momentum at the contact point. */
export function couplePlanarEdges(
  mesh: SoftMesh2D,
  other: ParticleSystem2D,
  thickness = 0,
  friction = 0,
): number {
  nonnegative(thickness, "edge thickness");
  nonnegative(friction, "edge friction");
  if (mesh.particles === other) throw new RangeError("Edge boundary requires distinct groups");
  const a = mesh.particles.data.fields,
    b = other.data.fields;
  let count = 0;
  mesh.edges((i, j) => {
    for (let k = 0; k < other.size; k++) {
      const dx = a.x[j]! - a.x[i]!,
        dy = a.y[j]! - a.y[i]!,
        length = dx * dx + dy * dy,
        t = length
          ? Math.max(0, Math.min(1, ((b.x[k]! - a.x[i]!) * dx + (b.y[k]! - a.y[i]!) * dy) / length))
          : 0,
        u = 1 - t;
      const rx = b.x[k]! - (a.x[i]! + t * dx),
        ry = b.y[k]! - (a.y[i]! + t * dy),
        distance = Math.hypot(rx, ry),
        depth = thickness + b.radius[k]! - distance;
      if (depth < 0) continue;
      const wi = a.invMass[i]!,
        wj = a.invMass[j]!,
        wk = b.invMass[k]!,
        weight = wk + u * u * wi + t * t * wj;
      if (!weight) continue;
      const vx = b.vx[k]! - u * a.vx[i]! - t * a.vx[j]!,
        vy = b.vy[k]! - u * a.vy[i]! - t * a.vy[j]!;
      let nx = distance ? rx / distance : length ? -dy / Math.sqrt(length) : 1,
        ny = distance ? ry / distance : length ? dx / Math.sqrt(length) : 0;
      if (!distance && vx * nx + vy * ny > 0) {
        nx = -nx;
        ny = -ny;
      }
      const correction = depth / weight,
        normal = Math.max(0, -(vx * nx + vy * ny) / weight),
        tangent = Math.max(
          -friction * normal,
          Math.min(friction * normal, -(-vx * ny + vy * nx) / weight),
        );
      const jx = normal * nx - tangent * ny,
        jy = normal * ny + tangent * nx;
      b.x[k] = b.x[k]! + wk * correction * nx;
      b.y[k] = b.y[k]! + wk * correction * ny;
      b.vx[k] = b.vx[k]! + wk * jx;
      b.vy[k] = b.vy[k]! + wk * jy;
      a.x[i] = a.x[i]! - wi * u * correction * nx;
      a.y[i] = a.y[i]! - wi * u * correction * ny;
      a.vx[i] = a.vx[i]! - wi * u * jx;
      a.vy[i] = a.vy[i]! - wi * u * jy;
      a.x[j] = a.x[j]! - wj * t * correction * nx;
      a.y[j] = a.y[j]! - wj * t * correction * ny;
      a.vx[j] = a.vx[j]! - wj * t * jx;
      a.vy[j] = a.vy[j]! - wj * t * jy;
      count++;
    }
  });
  return count;
}
