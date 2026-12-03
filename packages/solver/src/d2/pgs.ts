import { prepareNormalBlocks, solveBlockNormals } from "../shared/normal-block.js";
import type { Bodies2D } from "@ningy/physics-dynamics";
import {
  refreshContactArms,
  witnessSeparation,
  type ContactBatch,
  type ContactFields,
} from "@ningy/physics-constraints";
import type { SolverSettings } from "../shared/settings.js";
import { prepareImpulses } from "../shared/projection.js";
type Fields = Bodies2D["data"]["fields"];
function apply(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  x: number,
  y: number,
): void {
  const wa = f.invMass[a]!,
    wb = f.invMass[b]!;
  f.vx[a] = f.vx[a]! - wa * x;
  f.vy[a] = f.vy[a]! - wa * y;
  f.vx[b] = f.vx[b]! + wb * x;
  f.vy[b] = f.vy[b]! + wb * y;
  f.omega[a] = f.omega[a]! - f.invInertia[a]! * (c.rax[i]! * y - c.ray[i]! * x);
  f.omega[b] = f.omega[b]! + f.invInertia[b]! * (c.rbx[i]! * y - c.rby[i]! * x);
}
function effective(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  x: number,
  y: number,
): number {
  const ja = c.rax[i]! * y - c.ray[i]! * x,
    jb = c.rbx[i]! * y - c.rby[i]! * x;
  return (
    1 / (f.invMass[a]! + f.invMass[b]! + ja * ja * f.invInertia[a]! + jb * jb * f.invInertia[b]!)
  );
}
function speed(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  x: number,
  y: number,
): number {
  const vx = f.vx[b]! - f.vx[a]! - f.omega[b]! * c.rby[i]! + f.omega[a]! * c.ray[i]!;
  const vy = f.vy[b]! - f.vy[a]! + f.omega[b]! * c.rbx[i]! - f.omega[a]! * c.rax[i]!;
  return vx * x + vy * y;
}
export function solveContacts2D(
  bodies: Bodies2D,
  batch: ContactBatch,
  s: SolverSettings,
  dtRatio = 1,
  dt = 1 / 60,
) {
  const f = bodies.data.fields,
    c = batch.data.fields;
  for (let i = 0; i < batch.size; i++) {
    const a = c.a[i]!,
      b = c.b[i]!,
      nx = c.nx[i]!,
      ny = c.ny[i]!;
    if ((!f.invMass[a] || f.sleeping[a]) && (!f.invMass[b] || f.sleeping[b])) {
      c.normalMass[i] = 0;
      continue;
    }
    c.normalMass[i] =
      f.invMass[a]! + f.invMass[b]! > 0 && !c.sensor[i] ? effective(f, c, i, a, b, nx, ny) : 0;
    if (c.normalMass[i]) c.tangentMass[i] = effective(f, c, i, a, b, -ny, nx);
    prepareImpulses(
      c,
      i,
      speed(f, c, i, a, b, nx, ny),
      s,
      dtRatio,
      dt,
      witnessSeparation(c, i, f, a, b) - c.targetSeparation[i]!,
    );
  }
  const normalSpeed = (i: number) => speed(f, c, i, c.a[i]!, c.b[i]!, c.nx[i]!, c.ny[i]!);
  const applyNormal = (i: number, j: number) =>
    apply(f, c, i, c.a[i]!, c.b[i]!, j * c.nx[i]!, j * c.ny[i]!);
  if (s.blockSolving)
    prepareNormalBlocks(batch, (i, j) => {
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        mx = c.nx[j]!,
        my = c.ny[j]!;
      return (
        (f.invMass[a]! + f.invMass[b]!) * (nx * mx + ny * my) +
        f.invInertia[a]! * (c.rax[i]! * ny - c.ray[i]! * nx) * (c.rax[j]! * my - c.ray[j]! * mx) +
        f.invInertia[b]! * (c.rbx[i]! * ny - c.rby[i]! * nx) * (c.rbx[j]! * my - c.rby[j]! * mx)
      );
    });
  if (s.warmStarting)
    for (let i = 0; i < batch.size; i++)
      if (c.normalMass[i])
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
      if (!c.normalMass[i]) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        old = c.normalImpulse[i]!;
      const block = s.blockSolving ? batch.blockAt(i) : undefined;
      if (block && block.leader >= 0) {
        if (block.leader === i) solveBlockNormals(block, c, normalSpeed, applyNormal);
      } else {
        const next = Math.max(0, old + (c.targetVelocity[i]! - normalSpeed(i)) * c.normalMass[i]!);
        c.normalImpulse[i] = next;
        if (next !== old) applyNormal(i, next - old);
      }
      const normal = c.normalImpulse[i]!;
      const oldT = -ny * c.tx[i]! + nx * c.ty[i]!,
        limit = c.friction[i]! * normal;
      const tangent = Math.max(
        -limit,
        Math.min(limit, oldT - speed(f, c, i, a, b, -ny, nx) * c.tangentMass[i]!),
      );
      c.tx[i] = -ny * tangent;
      c.ty[i] = nx * tangent;
      apply(f, c, i, a, b, -ny * (tangent - oldT), nx * (tangent - oldT));
    }
  for (let pass = 0; s.splitImpulse && pass < s.positionIterations; pass++) {
    let changed = false;
    for (let i = 0; i < batch.size; i++) {
      if (!c.normalMass[i]) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!;
      refreshContactArms(c, i, f, a, b);
      const error = c.targetSeparation[i]! - witnessSeparation(c, i, f, a, b) - s.penetrationSlop;
      if (error <= 0) continue;
      const j =
          Math.min(s.maxCorrection, s.positionCorrection * error) *
          effective(f, c, i, a, b, nx, ny),
        x = j * nx,
        y = j * ny;
      f.x[a] = f.x[a]! - f.invMass[a]! * x;
      f.y[a] = f.y[a]! - f.invMass[a]! * y;
      f.x[b] = f.x[b]! + f.invMass[b]! * x;
      f.y[b] = f.y[b]! + f.invMass[b]! * y;
      f.angle[a] = f.angle[a]! - f.invInertia[a]! * (c.rax[i]! * y - c.ray[i]! * x);
      f.angle[b] = f.angle[b]! + f.invInertia[b]! * (c.rbx[i]! * y - c.rby[i]! * x);
      changed = true;
    }
    if (!changed) break;
  }
  let residual = 0,
    active = false;
  for (let i = 0; i < batch.size; i++)
    if (c.normalMass[i]) {
      active = true;
      const gap = c.targetVelocity[i]! - speed(f, c, i, c.a[i]!, c.b[i]!, c.nx[i]!, c.ny[i]!);
      residual = Math.max(residual, c.normalImpulse[i]! > 0 ? Math.abs(gap) : Math.max(0, gap));
    }
  return { residual, iterations: active ? s.velocityIterations : 0 };
}
