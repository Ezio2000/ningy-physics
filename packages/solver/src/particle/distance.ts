import type { DistanceConstraints } from "@ningy/physics-constraints";
import {
  directionalWeight,
  projectDistanceRow,
  type PointMotion,
  type WorkerPool,
  type ConstraintSchedule,
} from "@ningy/physics-compute";
export type { PointMotion } from "@ningy/physics-compute";
export interface PointIndex {
  rowOf(key: number): number;
}

/** XPBD with one scalar multiplier per constraint and substep. Position corrections also change endpoint velocities. */
export function solveDistances<K extends string>(
  batch: DistanceConstraints<K>,
  index: PointIndex,
  p: PointMotion,
  h: number,
  iterations: number,
): void {
  const c = prepareRows(batch, index);
  for (let pass = 0; pass < iterations; pass++)
    for (let i = 0; i < batch.size; i++) projectDistanceRow(c, p, i, 1 / h);
  finishRows(batch, p, h);
}
export async function solveDistancesAsync<K extends string>(
  batch: DistanceConstraints<K>,
  index: PointIndex,
  p: PointMotion,
  count: number,
  h: number,
  iterations: number,
  pool: WorkerPool,
  schedule: ConstraintSchedule,
): Promise<void> {
  const c = prepareRows(batch, index);
  await pool.projectDistances(p, count, c, batch.size, h, iterations, schedule);
  finishRows(batch, p, h);
}
function prepareRows<K extends string>(batch: DistanceConstraints<K>, index: PointIndex) {
  const c = batch.data.fields;
  for (let i = 0; i < batch.size; i++) {
    c.a[i] = index.rowOf(c.keyA[i]!);
    c.b[i] = index.rowOf(c.keyB[i]!);
    c.lambda[i] = 0;
  }
  return c;
}
function finishRows<K extends string>(
  batch: DistanceConstraints<K>,
  p: PointMotion,
  h: number,
): void {
  const c = batch.data.fields,
    invH = 1 / h,
    invH2 = invH * invH;
  for (let i = batch.size - 1; i >= 0; i--) {
    if (
      (!p.invMass[c.a[i]!] || p.sleeping?.[c.a[i]!]) &&
      (!p.invMass[c.b[i]!] || p.sleeping?.[c.b[i]!])
    )
      continue;
    c.force[i] = Math.abs(c.lambda[i]!) * invH2;
    if (c.force[i]! > c.breakForce[i]!) {
      batch.eraseRow(i);
      continue;
    }
    if (c.damping[i] === 0) continue;
    const a = c.a[i]!,
      b = c.b[i]!,
      wa = p.invMass[a]!,
      wb = p.invMass[b]!;
    if (wa + wb === 0) continue;
    const nx = c.nx[i]!,
      ny = c.ny[i]!,
      nz = c.nz[i]!,
      speed =
        (p.vx[b]! - p.vx[a]!) * nx +
        (p.vy[b]! - p.vy[a]!) * ny +
        (p.vz ? (p.vz[b]! - p.vz[a]!) * nz : 0);
    const ma = p.linearLock?.[a] ?? 0,
      mb = p.linearLock?.[b] ?? 0,
      weight = directionalWeight(wa, ma, nx, ny, nz) + directionalWeight(wb, mb, nx, ny, nz);
    if (!weight) continue;
    const impulse = (-speed * -Math.expm1(-c.damping[i]! * h)) / weight;
    if (!(ma & 1)) p.vx[a] = p.vx[a]! - wa * impulse * nx;
    if (!(ma & 2)) p.vy[a] = p.vy[a]! - wa * impulse * ny;
    if (!(mb & 1)) p.vx[b] = p.vx[b]! + wb * impulse * nx;
    if (!(mb & 2)) p.vy[b] = p.vy[b]! + wb * impulse * ny;
    if (p.vz) {
      if (!(ma & 4)) p.vz[a] = p.vz[a]! - wa * impulse * nz;
      if (!(mb & 4)) p.vz[b] = p.vz[b]! + wb * impulse * nz;
    }
  }
}
