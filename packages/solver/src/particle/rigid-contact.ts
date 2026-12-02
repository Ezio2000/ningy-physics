import { directionalWeight } from "@ningy/physics-compute";
import { integer, type RealArray } from "@ningy/physics-core";
import { applyAngularImpulse3D, inverseInertiaDot, type Bodies3D } from "@ningy/physics-dynamics";
import {
  aggregateDistance,
  PointSupport,
  materialParameters,
  type Colliders3D,
} from "@ningy/physics-collision";

export interface ParticleContactBatch {
  readonly size: number;
  readonly fields: Readonly<
    Record<"x" | "y" | "z" | "vx" | "vy" | "vz" | "invMass" | "radius", RealArray>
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
    this.friction = materialParameters.dynamicFriction.parse(options.friction ?? 0.5);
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
  wake?: (key: number) => void,
): number {
  const p = particles.fields,
    b = bodies.data.fields,
    c = colliders.data.fields;
  let contacts = 0;
  const witness = new Float64Array(6),
    point = new PointSupport(3);
  for (let j = 0; j < colliders.index.size; j++) {
    if (c.sensor[j] || !(surface.mask & c.layer[j]!) || !(surface.layer & c.mask[j]!)) continue;
    const row = bodies.row(colliders.index.keyAt(j)),
      radius = c.radius[j]!,
      wr = b.invMass[row]!,
      mask = b.linearLock[row]!,
      wxMass = mask & 1 ? 0 : wr,
      wyMass = mask & 2 ? 0 : wr,
      wzMass = mask & 4 ? 0 : wr;
    const box = colliders.boxAt(j),
      advanced = colliders.advancedAt(j);
    if (advanced)
      advanced.setSpatial(
        b.x[row]!,
        b.y[row]!,
        b.z[row]!,
        b.qx[row]!,
        b.qy[row]!,
        b.qz[row]!,
        b.qw[row]!,
      );
    if (box) box.setQuaternion(b.qx[row]!, b.qy[row]!, b.qz[row]!, b.qw[row]!);
    const drift = colliders.materials.surface(j),
      localThreshold = colliders.materials.shared(j)
        ? colliders.materials.resolved(j, c).restitutionThreshold
        : "inherit",
      impactThreshold = localThreshold === "inherit" ? threshold : localThreshold;
    const mu = Math.sqrt(surface.friction) * Math.sqrt(c.friction[j]!),
      restitution = Math.max(surface.restitution, c.restitution[j]!);
    for (let i = 0; i < particles.size; i++) {
      const wp = p.invMass[i]!,
        total = wr + wp;
      if (total === 0) continue;
      const x = p.x[i]! - b.x[row]!,
        y = p.y[i]! - b.y[row]!,
        z = p.z[i]! - b.z[row]!;
      let nx: number, ny: number, nz: number, depth: number, rx: number, ry: number, rz: number;
      const composite = colliders.aggregateAt(j);
      if (composite) {
        composite.setPose(
          b.x[row]!,
          b.y[row]!,
          b.z[row]!,
          b.qx[row]!,
          b.qy[row]!,
          b.qz[row]!,
          b.qw[row]!,
        );
        point.x = p.x[i]!;
        point.y = p.y[i]!;
        point.z = p.z[i]!;
        const w = aggregateDistance(point, composite, p.radius[i]!, colliders.convexQuery, {
          mask: surface.mask,
          layer: surface.layer,
        });
        if (!w) continue;
        depth = p.radius[i]! - w.distance;
        nx = -w.normal[0];
        ny = -w.normal[1];
        nz = -w.normal[2];
        rx = w.pointB[0] - composite.x;
        ry = w.pointB[1] - composite.y;
        rz = w.pointB[2] - composite.z;
      } else if (advanced) {
        advanced.x = b.x[row]!;
        advanced.y = b.y[row]!;
        advanced.z = b.z[row]!;
        const span = radius + p.radius[i]!;
        if (x * x + y * y + z * z > span * span) continue;
        point.x = p.x[i]!;
        point.y = p.y[i]!;
        point.z = p.z[i]!;
        const w = colliders.convexQuery.distance(advanced, point);
        depth = p.radius[i]! - w.distance;
        if (depth < 0) continue;
        [nx, ny, nz] = w.normal;
        rx = w.pointA[0] - advanced.x;
        ry = w.pointA[1] - advanced.y;
        rz = w.pointA[2] - advanced.z;
      } else if (box) {
        const distance = box.surface(x, y, z, witness);
        depth = p.radius[i]! - distance;
        if (depth < 0) continue;
        nx = witness[0]!;
        ny = witness[1]!;
        nz = witness[2]!;
        rx = witness[3]!;
        ry = witness[4]!;
        rz = witness[5]!;
      } else if (radius === 0) {
        rx = ry = rz = 0;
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
        rx = radius * nx;
        ry = radius * ny;
        rz = radius * nz;
      }
      contacts++;
      const normalWeight = wp + directionalWeight(wr, mask, nx, ny, nz);
      const cp = normalWeight ? (depth * wp) / normalWeight : 0,
        cr = normalWeight ? depth / normalWeight : 0;
      p.x[i] = p.x[i]! + cp * nx;
      p.y[i] = p.y[i]! + cp * ny;
      p.z[i] = p.z[i]! + cp * nz;
      b.x[row] = b.x[row]! - cr * wxMass * nx;
      b.y[row] = b.y[row]! - cr * wyMass * ny;
      b.z[row] = b.z[row]! - cr * wzMass * nz;
      const wx = b.wx[row]!,
        wy = b.wy[row]!,
        wz = b.wz[row]!;
      let vx = p.vx[i]! - b.vx[row]! - wy * rz + wz * ry,
        vy = p.vy[i]! - b.vy[row]! - wz * rx + wx * rz,
        vz = p.vz[i]! - b.vz[row]! - wx * ry + wy * rx;
      const vn = vx * nx + vy * ny + vz * nz;
      if (vn >= 0) continue;
      const ax = ry * nz - rz * ny,
        ay = rz * nx - rx * nz,
        az = rx * ny - ry * nx;
      const k = normalWeight + inverseInertiaDot(b, row, ax, ay, az, ax, ay, az);
      if (!k) continue;
      const normal = (-(1 + (vn < -impactThreshold ? restitution : 0)) * vn) / k;
      applyAngularImpulse3D(b, row, -normal * ax, -normal * ay, -normal * az);
      // The off-center normal impulse can change tangential slip. Use post-normal contact velocity.
      const dwx = b.wx[row]! - wx,
        dwy = b.wy[row]! - wy,
        dwz = b.wz[row]! - wz;
      vx += normal * (wp + wxMass) * nx - dwy * rz + dwz * ry;
      vy += normal * (wp + wyMass) * ny - dwz * rx + dwx * rz;
      vz += normal * (wp + wzMass) * nz - dwx * ry + dwy * rx;
      vx -= drift[0];
      vy -= drift[1];
      vz -= drift[2];
      const along = vx * nx + vy * ny + vz * nz,
        tx = vx - along * nx,
        ty = vy - along * ny,
        tz = vz - along * nz,
        slip = Math.hypot(tx, ty, tz);
      const ux = ry * tz - rz * ty,
        uy = rz * tx - rx * tz,
        uz = rx * ty - ry * tx;
      const tangent = slip
        ? Math.min(
            1 /
              (wp +
                directionalWeight(wr, mask, tx / slip, ty / slip, tz / slip) +
                inverseInertiaDot(b, row, ux, uy, uz, ux, uy, uz) / (slip * slip)),
            (mu * normal) / slip,
          )
        : 0;
      if (wr && normal > 0) wake?.(colliders.index.keyAt(j));
      const jx = normal * nx - tangent * tx,
        jy = normal * ny - tangent * ty,
        jz = normal * nz - tangent * tz;
      p.vx[i] = p.vx[i]! + wp * jx;
      p.vy[i] = p.vy[i]! + wp * jy;
      p.vz[i] = p.vz[i]! + wp * jz;
      b.vx[row] = b.vx[row]! - wxMass * jx;
      b.vy[row] = b.vy[row]! - wyMass * jy;
      b.vz[row] = b.vz[row]! - wzMass * jz;
      applyAngularImpulse3D(b, row, tangent * ux, tangent * uy, tangent * uz);
    }
  }
  return contacts;
}
