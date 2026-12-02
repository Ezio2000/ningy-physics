import type { Bodies2D } from "@ningy/physics-dynamics";
import type { ContactBatch, ContactFields } from "@ningy/physics-constraints";
import type { SolverSettings } from "../shared/settings.js";
import { prepare, project } from "../shared/projection.js";
type Fields = Bodies2D["data"]["fields"];

function apply(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  jx: number,
  jy: number,
): void {
  const ia = f.invMass[a]!,
    ib = f.invMass[b]!,
    torque = c.nx[i]! * jy - c.ny[i]! * jx;
  f.vx[a] = f.vx[a]! - ia * jx;
  f.vy[a] = f.vy[a]! - ia * jy;
  f.vx[b] = f.vx[b]! + ib * jx;
  f.vy[b] = f.vy[b]! + ib * jy;
  f.omega[a] = f.omega[a]! - f.invInertia[a]! * c.armA[i]! * torque;
  f.omega[b] = f.omega[b]! - f.invInertia[b]! * c.armB[i]! * torque;
}
/** Sequential impulses for single-point circle contacts. The tangent is the 90-degree rotation of n. */
export function solveContacts2D(
  bodies: Bodies2D,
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
        );
  for (let pass = 0; pass < s.velocityIterations; pass++)
    for (let i = 0; i < batch.size; i++) {
      if (c.normalMass[i] === 0) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        vx = f.vx[b]! - f.vx[a]!,
        vy = f.vy[b]! - f.vy[a]!;
      const vn = vx * nx + vy * ny,
        old = c.normalImpulse[i]!,
        normal = Math.max(0, old + (c.targetVelocity[i]! - vn) * c.normalMass[i]!);
      const spin = c.armA[i]! * f.omega[a]! + c.armB[i]! * f.omega[b]!;
      const slip = -ny * vx + nx * vy - spin,
        oldT = -ny * c.tx[i]! + nx * c.ty[i]!,
        limit = c.friction[i]! * normal;
      const tangent = Math.max(-limit, Math.min(limit, oldT - slip * c.tangentMass[i]!));
      const jx = nx * (normal - old) - ny * (tangent - oldT),
        jy = ny * (normal - old) + nx * (tangent - oldT);
      c.normalImpulse[i] = normal;
      c.tx[i] = -ny * tangent;
      c.ty[i] = nx * tangent;
      apply(f, c, i, a, b, jx, jy);
    }
  project(f, batch, s);
}
