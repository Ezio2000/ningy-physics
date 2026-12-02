import type { Bodies3D } from "@ningy/physics-dynamics";
import type { ContactBatch, ContactFields } from "@ningy/physics-constraints";
import type { SolverSettings } from "../shared/settings.js";
import { prepare, project } from "../shared/projection.js";
type Fields = Bodies3D["data"]["fields"];

function apply(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  jx: number,
  jy: number,
  jz: number,
): void {
  const ia = f.invMass[a]!,
    ib = f.invMass[b]!;
  f.vx[a] = f.vx[a]! - ia * jx;
  f.vy[a] = f.vy[a]! - ia * jy;
  f.vz[a] = f.vz[a]! - ia * jz;
  f.vx[b] = f.vx[b]! + ib * jx;
  f.vy[b] = f.vy[b]! + ib * jy;
  f.vz[b] = f.vz[b]! + ib * jz;
  const nx = c.nx[i]!,
    ny = c.ny[i]!,
    nz = c.nz[i]!,
    tx = ny * jz - nz * jy,
    ty = nz * jx - nx * jz,
    tz = nx * jy - ny * jx;
  const ka = f.invInertia[a]! * c.armA[i]!,
    kb = f.invInertia[b]! * c.armB[i]!;
  f.wx[a] = f.wx[a]! - ka * tx;
  f.wy[a] = f.wy[a]! - ka * ty;
  f.wz[a] = f.wz[a]! - ka * tz;
  f.wx[b] = f.wx[b]! - kb * tx;
  f.wy[b] = f.wy[b]! - kb * ty;
  f.wz[b] = f.wz[b]! - kb * tz;
}
/** Project accumulated tangential impulse onto the isotropic Coulomb disk. */
export function solveContacts3D(
  bodies: Bodies3D,
  batch: ContactBatch,
  s: SolverSettings,
  dtRatio = 1,
): void {
  if (!batch.size) return;
  const f = bodies.data.fields,
    c = batch.data.fields;
  prepare(f, batch, s, dtRatio);
  if (s.warmStarting)
    for (let i = 0; i < batch.size; i++)
      if (c.normalMass[i] !== 0)
        apply(
          f,
          c,
          i,
          c.a[i]!,
          c.b[i]!,
          c.nx[i]! * c.normalImpulse[i]! + c.tx[i]!,
          c.ny[i]! * c.normalImpulse[i]! + c.ty[i]!,
          c.nz[i]! * c.normalImpulse[i]! + c.tz[i]!,
        );
  for (let pass = 0; pass < s.velocityIterations; pass++)
    for (let i = 0; i < batch.size; i++) {
      if (c.normalMass[i] === 0) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        nz = c.nz[i]!;
      const vx = f.vx[b]! - f.vx[a]!,
        vy = f.vy[b]! - f.vy[a]!,
        vz = f.vz[b]! - f.vz[a]!,
        vn = vx * nx + vy * ny + vz * nz;
      const old = c.normalImpulse[i]!,
        normal = Math.max(0, old + (c.targetVelocity[i]! - vn) * c.normalMass[i]!);
      const ra = c.armA[i]!,
        rb = c.armB[i]!,
        wx = ra * f.wx[a]! + rb * f.wx[b]!,
        wy = ra * f.wy[a]! + rb * f.wy[b]!,
        wz = ra * f.wz[a]! + rb * f.wz[b]!;
      const mass = c.tangentMass[i]!,
        ox = c.tx[i]!,
        oy = c.ty[i]!,
        oz = c.tz[i]!;
      let tx = ox - mass * (vx - vn * nx - wy * nz + wz * ny),
        ty = oy - mass * (vy - vn * ny - wz * nx + wx * nz),
        tz = oz - mass * (vz - vn * nz - wx * ny + wy * nx);
      const limit = c.friction[i]! * normal,
        length2 = tx * tx + ty * ty + tz * tz;
      if (length2 > limit * limit) {
        const scale = limit / Math.sqrt(length2);
        tx *= scale;
        ty *= scale;
        tz *= scale;
      }
      c.normalImpulse[i] = normal;
      c.tx[i] = tx;
      c.ty[i] = ty;
      c.tz[i] = tz;
      apply(
        f,
        c,
        i,
        a,
        b,
        nx * (normal - old) + tx - ox,
        ny * (normal - old) + ty - oy,
        nz * (normal - old) + tz - oz,
      );
    }
  project(f, batch, s);
}
