import type { DistanceConstraints } from "@ningy/physics-constraints";
export interface PointMotion {
  readonly x: Float64Array;
  readonly y: Float64Array;
  readonly z?: Float64Array;
  readonly vx: Float64Array;
  readonly vy: Float64Array;
  readonly vz?: Float64Array;
  readonly invMass: Float64Array;
  readonly sleeping?: Float64Array;
}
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
  const c = batch.data.fields,
    invH = 1 / h,
    invH2 = invH * invH;
  for (let i = 0; i < batch.size; i++) {
    c.a[i] = index.rowOf(c.keyA[i]!);
    c.b[i] = index.rowOf(c.keyB[i]!);
    c.lambda[i] = 0;
  }
  for (let pass = 0; pass < iterations; pass++) {
    for (let i = 0; i < batch.size; i++) {
      const a = c.a[i]!,
        b = c.b[i]!,
        wa = p.invMass[a]!,
        wb = p.invMass[b]!;
      if ((!wa || p.sleeping?.[a]) && (!wb || p.sleeping?.[b])) continue;
      const x = p.x[b]! - p.x[a]!,
        y = p.y[b]! - p.y[a]!,
        z = p.z ? p.z[b]! - p.z[a]! : 0,
        length = Math.hypot(x, y, z);
      if (length > 0) {
        c.nx[i] = x / length;
        c.ny[i] = y / length;
        c.nz[i] = z / length;
      }
      const nx = c.nx[i]!,
        ny = c.ny[i]!,
        nz = c.nz[i]!,
        alpha = c.compliance[i]! * invH2;
      const dl = -(length - c.length[i]! + alpha * c.lambda[i]!) / (wa + wb + alpha);
      c.lambda[i] = c.lambda[i]! + dl;
      const da = wa * dl,
        db = wb * dl;
      p.x[a] = p.x[a]! - da * nx;
      p.y[a] = p.y[a]! - da * ny;
      p.x[b] = p.x[b]! + db * nx;
      p.y[b] = p.y[b]! + db * ny;
      p.vx[a] = p.vx[a]! - da * nx * invH;
      p.vy[a] = p.vy[a]! - da * ny * invH;
      p.vx[b] = p.vx[b]! + db * nx * invH;
      p.vy[b] = p.vy[b]! + db * ny * invH;
      if (p.z && p.vz) {
        p.z[a] = p.z[a]! - da * nz;
        p.z[b] = p.z[b]! + db * nz;
        p.vz[a] = p.vz[a]! - da * nz * invH;
        p.vz[b] = p.vz[b]! + db * nz * invH;
      }
    }
  }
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
    const impulse = (-speed * -Math.expm1(-c.damping[i]! * h)) / (wa + wb);
    p.vx[a] = p.vx[a]! - wa * impulse * nx;
    p.vy[a] = p.vy[a]! - wa * impulse * ny;
    p.vx[b] = p.vx[b]! + wb * impulse * nx;
    p.vy[b] = p.vy[b]! + wb * impulse * ny;
    if (p.vz) {
      p.vz[a] = p.vz[a]! - wa * impulse * nz;
      p.vz[b] = p.vz[b]! + wb * impulse * nz;
    }
  }
}
