import { prepareNormalBlocks, solveBlockNormals } from "../shared/normal-block.js";
import { applyAngularImpulse3D, inverseInertiaDot, type Bodies3D } from "@ningy/physics-dynamics";
import {
  refreshContactArms,
  witnessSeparation,
  type ContactBatch,
  type ContactFields,
} from "@ningy/physics-constraints";
import type { SolverSettings } from "../shared/settings.js";
import { prepareImpulses } from "../shared/projection.js";
type Fields = Bodies3D["data"]["fields"];
function apply(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  x: number,
  y: number,
  z: number,
): void {
  const wa = f.invMass[a]!,
    wb = f.invMass[b]!;
  f.vx[a] = f.vx[a]! - wa * x;
  f.vy[a] = f.vy[a]! - wa * y;
  f.vz[a] = f.vz[a]! - wa * z;
  f.vx[b] = f.vx[b]! + wb * x;
  f.vy[b] = f.vy[b]! + wb * y;
  f.vz[b] = f.vz[b]! + wb * z;
  applyAngularImpulse3D(
    f,
    a,
    c.raz[i]! * y - c.ray[i]! * z,
    c.rax[i]! * z - c.raz[i]! * x,
    c.ray[i]! * x - c.rax[i]! * y,
  );
  applyAngularImpulse3D(
    f,
    b,
    c.rby[i]! * z - c.rbz[i]! * y,
    c.rbz[i]! * x - c.rbx[i]! * z,
    c.rbx[i]! * y - c.rby[i]! * x,
  );
}
/** One angular block of J_u M⁻¹ J_vᵀ for a lever r and two world-space constraint directions. */
function angular(
  f: Fields,
  row: number,
  x: number,
  y: number,
  z: number,
  ux: number,
  uy: number,
  uz: number,
  vx: number,
  vy: number,
  vz: number,
): number {
  return inverseInertiaDot(
    f,
    row,
    y * uz - z * uy,
    z * ux - x * uz,
    x * uy - y * ux,
    y * vz - z * vy,
    z * vx - x * vz,
    x * vy - y * vx,
  );
}
function effective(
  f: Fields,
  c: ContactFields,
  i: number,
  a: number,
  b: number,
  ux: number,
  uy: number,
  uz: number,
  vx: number,
  vy: number,
  vz: number,
): number {
  return (
    (f.invMass[a]! + f.invMass[b]!) * (ux * vx + uy * vy + uz * vz) +
    angular(f, a, c.rax[i]!, c.ray[i]!, c.raz[i]!, ux, uy, uz, vx, vy, vz) +
    angular(f, b, c.rbx[i]!, c.rby[i]!, c.rbz[i]!, ux, uy, uz, vx, vy, vz)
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
  z: number,
): number {
  const vx =
    f.vx[b]! -
    f.vx[a]! +
    f.wy[b]! * c.rbz[i]! -
    f.wz[b]! * c.rby[i]! -
    f.wy[a]! * c.raz[i]! +
    f.wz[a]! * c.ray[i]!;
  const vy =
    f.vy[b]! -
    f.vy[a]! +
    f.wz[b]! * c.rbx[i]! -
    f.wx[b]! * c.rbz[i]! -
    f.wz[a]! * c.rax[i]! +
    f.wx[a]! * c.raz[i]!;
  const vz =
    f.vz[b]! -
    f.vz[a]! +
    f.wx[b]! * c.rby[i]! -
    f.wy[b]! * c.rbx[i]! -
    f.wx[a]! * c.ray[i]! +
    f.wy[a]! * c.rax[i]!;
  return vx * x + vy * y + vz * z;
}
function correct(
  bodies: Bodies3D,
  row: number,
  x: number,
  y: number,
  z: number,
  rx: number,
  ry: number,
  rz: number,
): void {
  const f = bodies.data.fields,
    w = f.invMass[row]!;
  if (!w) return;
  f.x[row] = f.x[row]! + w * x;
  f.y[row] = f.y[row]! + w * y;
  f.z[row] = f.z[row]! + w * z;
  const tx = ry * z - rz * y,
    ty = rz * x - rx * z,
    tz = rx * y - ry * x;
  if (tx || ty || tz)
    bodies.rotateBy(
      row,
      f.inverseXX[row]! * tx + f.inverseXY[row]! * ty + f.inverseXZ[row]! * tz,
      f.inverseXY[row]! * tx + f.inverseYY[row]! * ty + f.inverseYZ[row]! * tz,
      f.inverseXZ[row]! * tx + f.inverseYZ[row]! * ty + f.inverseZZ[row]! * tz,
    );
}
/** Full angular contact Jacobian with a coupled two-direction friction solve. */
export function solveContacts3D(
  bodies: Bodies3D,
  batch: ContactBatch,
  s: SolverSettings,
  ratio = 1,
  dt = 1 / 60,
) {
  const f = bodies.data.fields,
    c = batch.data.fields;
  for (let i = 0; i < batch.size; i++) {
    const a = c.a[i]!,
      b = c.b[i]!,
      nx = c.nx[i]!,
      ny = c.ny[i]!,
      nz = c.nz[i]!;
    if ((!f.invMass[a] || f.sleeping[a]) && (!f.invMass[b] || f.sleeping[b])) {
      c.normalMass[i] = 0;
      continue;
    }
    if (f.invMass[a]! + f.invMass[b]! !== 0 && !c.sensor[i]) {
      let ux = 0,
        uy: number,
        uz = 0;
      if (Math.abs(nx) > Math.abs(nz)) {
        ux = -ny;
        uy = nx;
      } else {
        uy = -nz;
        uz = ny;
      }
      const len = Math.hypot(ux, uy, uz);
      ux /= len;
      uy /= len;
      uz /= len;
      const vx = ny * uz - nz * uy,
        vy = nz * ux - nx * uz,
        vz = nx * uy - ny * ux;
      c.ux[i] = ux;
      c.uy[i] = uy;
      c.uz[i] = uz;
      c.normalMass[i] = 1 / effective(f, c, i, a, b, nx, ny, nz, nx, ny, nz);
      const uu = effective(f, c, i, a, b, ux, uy, uz, ux, uy, uz),
        vv = effective(f, c, i, a, b, vx, vy, vz, vx, vy, vz),
        uv = effective(f, c, i, a, b, ux, uy, uz, vx, vy, vz),
        det = uu * vv - uv * uv;
      c.tangentMass[i] = vv / det;
      c.tangentCross[i] = -uv / det;
      c.bitangentMass[i] = uu / det;
    } else c.normalMass[i] = 0;
    prepareImpulses(
      c,
      i,
      speed(f, c, i, a, b, nx, ny, nz),
      s,
      ratio,
      dt,
      witnessSeparation(c, i, f, a, b) - c.targetSeparation[i]!,
    );
  }
  const normalSpeed = (i: number) => speed(f, c, i, c.a[i]!, c.b[i]!, c.nx[i]!, c.ny[i]!, c.nz[i]!);
  const applyNormal = (i: number, j: number) =>
    apply(f, c, i, c.a[i]!, c.b[i]!, j * c.nx[i]!, j * c.ny[i]!, j * c.nz[i]!);
  if (s.blockSolving)
    prepareNormalBlocks(batch, (i, j) => {
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        mx = c.nx[j]!,
        my = c.ny[j]!,
        nz = c.nz[i]!,
        mz = c.nz[j]!;
      const angularBlock = (
        row: number,
        ax: number,
        ay: number,
        az: number,
        bx: number,
        by: number,
        bz: number,
      ) =>
        inverseInertiaDot(
          f,
          row,
          ay * nz - az * ny,
          az * nx - ax * nz,
          ax * ny - ay * nx,
          by * mz - bz * my,
          bz * mx - bx * mz,
          bx * my - by * mx,
        );
      return (
        (f.invMass[a]! + f.invMass[b]!) * (nx * mx + ny * my + nz * mz) +
        angularBlock(a, c.rax[i]!, c.ray[i]!, c.raz[i]!, c.rax[j]!, c.ray[j]!, c.raz[j]!) +
        angularBlock(b, c.rbx[i]!, c.rby[i]!, c.rbz[i]!, c.rbx[j]!, c.rby[j]!, c.rbz[j]!)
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
          c.nz[i]! * c.normalImpulse[i]! + c.tz[i]!,
        );
  for (let pass = 0; pass < s.velocityIterations; pass++)
    for (let i = 0; i < batch.size; i++) {
      if (!c.normalMass[i]) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        nz = c.nz[i]!,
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
      const ux = c.ux[i]!,
        uy = c.uy[i]!,
        uz = c.uz[i]!,
        vx = ny * uz - nz * uy,
        vy = nz * ux - nx * uz,
        vz = nx * uy - ny * ux;
      const su = speed(f, c, i, a, b, ux, uy, uz),
        sv = speed(f, c, i, a, b, vx, vy, vz),
        ox = c.tx[i]!,
        oy = c.ty[i]!,
        oz = c.tz[i]!;
      if (su === 0 && sv === 0 && ox === 0 && oy === 0 && oz === 0) continue;
      const du = -su * c.tangentMass[i]! - sv * c.tangentCross[i]!,
        dv = -su * c.tangentCross[i]! - sv * c.bitangentMass[i]!;
      let tx = ox + du * ux + dv * vx,
        ty = oy + du * uy + dv * vy,
        tz = oz + du * uz + dv * vz;
      const limit = c.friction[i]! * normal,
        len = Math.hypot(tx, ty, tz);
      if (len > limit) {
        const k = limit / len;
        tx *= k;
        ty *= k;
        tz *= k;
      }
      apply(f, c, i, a, b, tx - ox, ty - oy, tz - oz);
      c.tx[i] = tx;
      c.ty[i] = ty;
      c.tz[i] = tz;
    }
  for (let pass = 0; s.splitImpulse && pass < s.positionIterations; pass++) {
    let changed = false;
    for (let i = 0; i < batch.size; i++) {
      if (!c.normalMass[i]) continue;
      const a = c.a[i]!,
        b = c.b[i]!,
        nx = c.nx[i]!,
        ny = c.ny[i]!,
        nz = c.nz[i]!;
      refreshContactArms(c, i, f, a, b);
      const error = c.targetSeparation[i]! - witnessSeparation(c, i, f, a, b) - s.penetrationSlop;
      if (error <= 0) continue;
      const j =
        Math.min(s.maxCorrection, s.positionCorrection * error) /
        effective(f, c, i, a, b, nx, ny, nz, nx, ny, nz);
      correct(bodies, a, -j * nx, -j * ny, -j * nz, c.rax[i]!, c.ray[i]!, c.raz[i]!);
      correct(bodies, b, j * nx, j * ny, j * nz, c.rbx[i]!, c.rby[i]!, c.rbz[i]!);
      changed = true;
    }
    if (!changed) break;
  }
  let residual = 0,
    active = false;
  for (let i = 0; i < batch.size; i++)
    if (c.normalMass[i]) {
      active = true;
      const gap =
        c.targetVelocity[i]! - speed(f, c, i, c.a[i]!, c.b[i]!, c.nx[i]!, c.ny[i]!, c.nz[i]!);
      residual = Math.max(residual, c.normalImpulse[i]! > 0 ? Math.abs(gap) : Math.max(0, gap));
    }
  return { residual, iterations: active ? s.velocityIterations : 0 };
}
