import { integer } from "@ningy/physics-core";
import { applyAngularImpulse3D, inverseInertiaDot, type Bodies3D } from "@ningy/physics-dynamics";
import { materialParameters, type Colliders3D } from "@ningy/physics-collision";

export interface ParticleContactBatch {
  readonly size: number;
  readonly fields: Readonly<
    Record<"x" | "y" | "z" | "vx" | "vy" | "vz" | "invMass" | "radius", Float64Array>
  >;
}
export interface ParticleSurfaceOptions {
  readonly friction?: number;
  readonly restitution?: number;
  readonly layer?: number;
  readonly mask?: number;
}
/** Validated surface properties shared by a point-mass particle group. */
export class ParticleSurface {
  readonly friction: number;
  readonly restitution: number;
  readonly layer: number;
  readonly mask: number;
  constructor(options: ParticleSurfaceOptions = {}) {
    this.friction = materialParameters.friction.parse(options.friction ?? 0.5);
    this.restitution = materialParameters.restitution.parse(options.restitution ?? 0);
    this.layer = integer(options.layer ?? 1, 0, 0xffffffff, "particle layer");
    this.mask = integer(options.mask ?? 0xffffffff, 0, 0xffffffff, "particle mask");
  }
}
/** Resolve a batch against round rigid colliders. Corrections preserve center of mass and impulses act equally and oppositely. */
export function coupleParticleContacts(
  particles: ParticleContactBatch,
  bodies: Bodies3D,
  colliders: Colliders3D,
  surface: ParticleSurface,
  threshold: number,
): number {
  const p = particles.fields,
    b = bodies.data.fields,
    c = colliders.data.fields;
  let contacts = 0;
  for (let j = 0; j < colliders.index.size; j++) {
    if (c.sensor[j] || !(surface.mask & c.layer[j]!) || !(surface.layer & c.mask[j]!)) continue;
    const row = bodies.row(colliders.index.keyAt(j)),
      radius = c.radius[j]!,
      wr = b.invMass[row]!;
    const mu = Math.sqrt(surface.friction) * Math.sqrt(c.friction[j]!),
      restitution = Math.max(surface.restitution, c.restitution[j]!);
    for (let i = 0; i < particles.size; i++) {
      const wp = p.invMass[i]!,
        total = wr + wp;
      if (total === 0) continue;
      const x = p.x[i]! - b.x[row]!,
        y = p.y[i]! - b.y[row]!,
        z = p.z[i]! - b.z[row]!;
      let nx: number, ny: number, nz: number, depth: number;
      if (radius === 0) {
        nx = c.nx[j]!;
        ny = c.ny[j]!;
        nz = c.nz[j]!;
        depth = p.radius[i]! - (x * nx + y * ny + z * nz);
        if (depth < 0) continue;
      } else {
        const r = radius + p.radius[i]!,
          squared = x * x + y * y + z * z;
        if (squared > r * r) continue;
        const distance = Math.sqrt(squared);
        nx = distance ? x / distance : 1;
        ny = distance ? y / distance : 0;
        nz = distance ? z / distance : 0;
        depth = r - distance;
      }
      contacts++;
      const cp = (depth * wp) / total,
        cr = (depth * wr) / total;
      p.x[i] = p.x[i]! + cp * nx;
      p.y[i] = p.y[i]! + cp * ny;
      p.z[i] = p.z[i]! + cp * nz;
      b.x[row] = b.x[row]! - cr * nx;
      b.y[row] = b.y[row]! - cr * ny;
      b.z[row] = b.z[row]! - cr * nz;
      const wx = b.wx[row]!,
        wy = b.wy[row]!,
        wz = b.wz[row]!;
      const vx = p.vx[i]! - b.vx[row]! - radius * (wy * nz - wz * ny),
        vy = p.vy[i]! - b.vy[row]! - radius * (wz * nx - wx * nz),
        vz = p.vz[i]! - b.vz[row]! - radius * (wx * ny - wy * nx);
      const vn = vx * nx + vy * ny + vz * nz;
      if (vn >= 0) continue;
      const normal = (-(1 + (vn < -threshold ? restitution : 0)) * vn) / total;
      const tx = vx - vn * nx,
        ty = vy - vn * ny,
        tz = vz - vn * nz,
        slip = Math.hypot(tx, ty, tz);
      const ax = ny * tz - nz * ty,
        ay = nz * tx - nx * tz,
        az = nx * ty - ny * tx;
      const tangent =
        slip > 0
          ? Math.min(
              1 /
                (total +
                  (radius * radius * inverseInertiaDot(b, row, ax, ay, az, ax, ay, az)) /
                    (slip * slip)),
              (mu * normal) / slip,
            )
          : 0;
      const jx = normal * nx - tangent * tx,
        jy = normal * ny - tangent * ty,
        jz = normal * nz - tangent * tz;
      p.vx[i] = p.vx[i]! + wp * jx;
      p.vy[i] = p.vy[i]! + wp * jy;
      p.vz[i] = p.vz[i]! + wp * jz;
      b.vx[row] = b.vx[row]! - wr * jx;
      b.vy[row] = b.vy[row]! - wr * jy;
      b.vz[row] = b.vz[row]! - wr * jz;
      applyAngularImpulse3D(
        b,
        row,
        -radius * (ny * jz - nz * jy),
        -radius * (nz * jx - nx * jz),
        -radius * (nx * jy - ny * jx),
      );
    }
  }
  return contacts;
}
