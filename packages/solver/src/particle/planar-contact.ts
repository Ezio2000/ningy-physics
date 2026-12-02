import type { RealArray } from "@ningy/physics-core";
import type { Bodies2D } from "@ningy/physics-dynamics";
import { PointSupport, type Colliders2D } from "@ningy/physics-collision";
import { directionalWeight } from "@ningy/physics-compute";
import type { ParticleSurface } from "./rigid-contact.js";
export interface PlanarContactBatch {
  readonly size: number;
  readonly fields: Readonly<Record<"x" | "y" | "vx" | "vy" | "radius" | "invMass", RealArray>>;
}
/** Two-way planar rigid/particle impulses. The rigid contact lever contributes (r×n)²/I to effective inverse mass. */
export function couplePlanarContacts(
  particles: PlanarContactBatch,
  bodies: Bodies2D,
  colliders: Colliders2D,
  s: ParticleSurface,
  threshold: number,
  wake: (key: number) => void,
): number {
  const p = particles.fields,
    b = bodies.data.fields,
    c = colliders.data.fields,
    point = new PointSupport(2);
  let contacts = 0;
  for (let row = 0; row < colliders.index.size; row++) {
    if (c.sensor[row] || !(s.layer & c.mask[row]!) || !(s.mask & c.layer[row]!)) continue;
    const key = colliders.index.keyAt(row),
      j = bodies.row(key),
      mass = b.invMass[j]!,
      mask = b.linearLock[j]!,
      mx = mask & 1 ? 0 : mass,
      my = mask & 2 ? 0 : mass,
      ii = bodies.inverseInertia(j),
      radius = c.radius[row]!,
      proxy = radius ? colliders.convexAt(row) : undefined,
      mu = Math.sqrt(s.friction * c.friction[row]!),
      e = Math.max(s.restitution, c.restitution[row]!),
      belt = colliders.materials.surface(row);
    for (let i = 0; i < particles.size; i++) {
      const wp = p.invMass[i]!;
      if (!wp && !mass) continue;
      const x = p.x[i]!,
        y = p.y[i]!,
        dx = x - b.x[j]!,
        dy = y - b.y[j]!;
      let nx: number, ny: number, rx: number, ry: number, depth: number;
      if (proxy) {
        if (dx * dx + dy * dy > (radius + p.radius[i]!) ** 2) continue;
        point.x = x;
        point.y = y;
        proxy.setPlanar(b.x[j]!, b.y[j]!, b.angle[j]!);
        const hit = colliders.convexQuery.distance(proxy, point);
        depth = p.radius[i]! - hit.distance;
        [nx, ny] = hit.normal;
        rx = hit.pointA[0] - b.x[j]!;
        ry = hit.pointA[1] - b.y[j]!;
      } else {
        nx = c.nx[row]!;
        ny = c.ny[row]!;
        const gap = dx * nx + dy * ny;
        depth = p.radius[i]! - gap;
        rx = dx - gap * nx;
        ry = dy - gap * ny;
      }
      if (depth < 0) continue;
      contacts++;
      const rn = rx * ny - ry * nx,
        kn = wp + directionalWeight(mass, mask, nx, ny, 0) + ii * rn * rn;
      if (!kn) continue;
      if (depth > 0) {
        const jn = depth / kn;
        p.x[i] = x + wp * jn * nx;
        p.y[i] = y + wp * jn * ny;
        b.x[j] = b.x[j]! - mx * jn * nx;
        b.y[j] = b.y[j]! - my * jn * ny;
        b.angle[j] = b.angle[j]! - ii * jn * rn;
      }
      let vx = p.vx[i]! - b.vx[j]! + b.omega[j]! * ry,
        vy = p.vy[i]! - b.vy[j]! - b.omega[j]! * rx;
      const vn = vx * nx + vy * ny;
      if (vn >= 0) continue;
      const normal = (-(1 + (vn < -threshold ? e : 0)) * vn) / kn;
      const tx = -ny,
        ty = nx,
        rt = rx * ty - ry * tx;
      vx += (wp + mx) * normal * nx - ii * normal * rn * ry - belt[0];
      vy += (wp + my) * normal * ny + ii * normal * rn * rx - belt[1];
      const kt = wp + directionalWeight(mass, mask, tx, ty, 0) + ii * rt * rt,
        limit = mu * normal,
        jt = kt ? Math.max(-limit, Math.min(limit, -(vx * tx + vy * ty) / kt)) : 0,
        jx = normal * nx + jt * tx,
        jy = normal * ny + jt * ty;
      p.vx[i] = p.vx[i]! + wp * jx;
      p.vy[i] = p.vy[i]! + wp * jy;
      b.vx[j] = b.vx[j]! - mx * jx;
      b.vy[j] = b.vy[j]! - my * jy;
      b.omega[j] = b.omega[j]! - ii * (rx * jy - ry * jx);
      if (mass) wake(key);
    }
  }
  bodies.enforceMotion();
  return contacts;
}
