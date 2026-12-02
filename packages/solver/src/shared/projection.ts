import type { ContactBatch } from "@ningy/physics-constraints";
import type { SolverSettings } from "./settings.js";

interface MotionFields {
  readonly invMass: Float64Array;
  readonly invInertia: Float64Array;
  readonly x: Float64Array;
  readonly y: Float64Array;
  readonly z?: Float64Array;
  readonly vx: Float64Array;
  readonly vy: Float64Array;
  readonly vz?: Float64Array;
}

/** Precompute all restitution targets from the same pre-impulse velocity state. */
export function prepare(
  f: MotionFields,
  batch: ContactBatch,
  settings: SolverSettings,
  dtRatio: number,
): void {
  const c = batch.data.fields;
  const factor = settings.warmStarting ? settings.warmStartFactor * dtRatio : 0;
  for (let i = 0; i < batch.size; i++) {
    const a = c.a[i]!,
      b = c.b[i]!,
      inv = f.invMass[a]! + f.invMass[b]!;
    if (inv === 0 || c.sensor[i]) {
      c.normalMass[i] = 0;
      c.normalImpulse[i] = 0;
      c.tx[i] = 0;
      c.ty[i] = 0;
      c.tz[i] = 0;
      continue;
    }
    const nx = c.nx[i]!,
      ny = c.ny[i]!,
      nz = c.nz[i]!,
      ra = c.armA[i]!,
      rb = c.armB[i]!;
    c.normalMass[i] = 1 / inv;
    c.tangentMass[i] = 1 / (inv + ra * ra * f.invInertia[a]! + rb * rb * f.invInertia[b]!);
    const speed =
      (f.vx[b]! - f.vx[a]!) * nx +
      (f.vy[b]! - f.vy[a]!) * ny +
      (f.vz ? (f.vz[b]! - f.vz[a]!) * nz : 0);
    c.targetVelocity[i] = speed < -settings.restitutionThreshold ? -speed * c.restitution[i]! : 0;
    c.targetSeparation[i] =
      (f.x[b]! - f.x[a]!) * nx +
      (f.y[b]! - f.y[a]!) * ny +
      (f.z ? (f.z[b]! - f.z[a]!) * nz : 0) +
      c.depth[i]!;
    const tangentLeak = c.tx[i]! * nx + c.ty[i]! * ny + c.tz[i]! * nz;
    c.normalImpulse[i] = factor * c.normalImpulse[i]!;
    c.tx[i] = factor * (c.tx[i]! - tangentLeak * nx);
    c.ty[i] = factor * (c.ty[i]! - tangentLeak * ny);
    c.tz[i] = factor * (c.tz[i]! - tangentLeak * nz);
  }
}
/** Project positions separately to avoid injecting kinetic energy during overlap recovery. */
export function project(f: MotionFields, batch: ContactBatch, s: SolverSettings): void {
  const c = batch.data.fields;
  for (let pass = 0; pass < s.positionIterations; pass++) {
    let corrected = false;
    for (let i = 0; i < batch.size; i++) {
      if (c.normalMass[i] === 0) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        nz = c.nz[i]!;
      const separation =
        (f.x[b]! - f.x[a]!) * nx + (f.y[b]! - f.y[a]!) * ny + (f.z ? (f.z[b]! - f.z[a]!) * nz : 0);
      const error = c.targetSeparation[i]! - separation - s.penetrationSlop;
      if (error <= 0) continue;
      const impulse = Math.min(s.maxCorrection, s.positionCorrection * error) * c.normalMass[i]!;
      const da = impulse * f.invMass[a]!,
        db = impulse * f.invMass[b]!;
      f.x[a] = f.x[a]! - da * nx;
      f.y[a] = f.y[a]! - da * ny;
      f.x[b] = f.x[b]! + db * nx;
      f.y[b] = f.y[b]! + db * ny;
      if (f.z) {
        f.z[a] = f.z[a]! - da * nz;
        f.z[b] = f.z[b]! + db * nz;
      }
      corrected = true;
    }
    if (!corrected) break;
  }
}
