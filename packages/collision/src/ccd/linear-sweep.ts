import { SupportSweep } from "./support-sweep.js";
import { BoxSweep, type RotationPath, type SweepSettings, type ConvexImpact } from "./box-sweep.js";
import type { SparseIndex } from "@ningy/physics-core";
import { enumParameter, numberParameter } from "@ningy/physics-config";
import { Float64Columns } from "@ningy/physics-memory";
import {
  createContactGeometry,
  type ColliderStore,
  type ContactGeometry,
} from "../shared/colliders.js";

export const ccdParameters = {
  ccdMode: enumParameter(["discrete", "sweep"] as const, "discrete", {
    description: "Linear CCD strategy",
  }),
  toiTolerance: numberParameter(1e-7, 1e-12, 1, {
    description: "Conservative advancement separation tolerance",
    unit: "m",
  }),
  toiIterations: numberParameter(
    128,
    1,
    4096,
    { description: "Maximum conservative advancement iterations" },
    "integer",
  ),
  maxToiEvents: numberParameter(
    32,
    1,
    4096,
    { description: "Maximum resolved impacts per integration substep" },
    "integer",
  ),
};
export interface SweepMotion {
  readonly vx: Float64Array;
  readonly vy: Float64Array;
  readonly vz?: Float64Array;
  readonly invMass: Float64Array;
  readonly omega?: Float64Array;
  readonly wx?: Float64Array;
  readonly wy?: Float64Array;
  readonly wz?: Float64Array;
}
/** Solve |d + vt|² = r² for the earliest approaching contact in [0, limit]. */
export function roundImpactTime(
  dx: number,
  dy: number,
  dz: number,
  vx: number,
  vy: number,
  vz: number,
  r: number,
  limit: number,
): number {
  const closing = dx * vx + dy * vy + dz * vz;
  if (closing >= 0) return Infinity;
  const gap = dx * dx + dy * dy + dz * dz - r * r;
  if (gap <= 0) return 0;
  const speed2 = vx * vx + vy * vy + vz * vz,
    disc = closing * closing - speed2 * gap;
  if (disc <= 0) return Infinity; // A tangent trajectory has no normal impulse.
  const t = gap / (-closing + Math.sqrt(disc));
  return t <= limit ? t : Infinity;
}

/** Continuous broad phase over swept x intervals, with analytic plane and ball TOI. Returned storage is borrowed. */
export class LinearSweep {
  private readonly motion = new Float64Columns(["vx", "vy", "vz", "invMass", "minX", "maxX"]);
  private readonly balls: number[] = [];
  private readonly planes: number[] = [];
  private readonly convex = new BoxSweep();
  private readonly support = new SupportSweep();
  private readonly analytic = createContactGeometry();
  private readonly pool = Array.from({ length: 4 }, createContactGeometry);
  private readonly hit = { time: Infinity, contacts: [] as ContactGeometry[], clamped: false };
  private keyA = 0;
  private keyB = 0;

  first(
    proxies: ColliderStore,
    index: SparseIndex,
    bodies: SweepMotion,
    dt: number,
    path: RotationPath,
    settings: SweepSettings,
  ): ConvexImpact | undefined {
    const f = proxies.data.fields;
    this.balls.length = 0;
    this.planes.length = 0;
    this.hit.time = Infinity;
    this.hit.contacts.length = 0;
    this.hit.clamped = false;
    while (this.motion.size < proxies.index.size) this.motion.append();
    const m = this.motion.fields;
    for (let i = 0; i < proxies.index.size; i++) {
      if (f.sensor[i]) continue;
      const b = index.rowOf(proxies.index.keyAt(i));
      m.vx[i] = bodies.vx[b]!;
      m.vy[i] = bodies.vy[b]!;
      m.vz[i] = bodies.vz?.[b] ?? 0;
      m.invMass[i] = bodies.invMass[b]!;
      const x = f.x[i]!,
        end = x + dt * m.vx[i]!,
        r = f.radius[i]!;
      m.minX[i] = Math.min(x, end) - r;
      m.maxX[i] = Math.max(x, end) + r;
      (r === 0 ? this.planes : this.balls).push(i);
    }
    this.balls.sort((a, b) => m.minX[a]! - m.minX[b]! || a - b);
    for (let i = 0; i < this.balls.length; i++) {
      const a = this.balls[i]!;
      for (let j = i + 1; j < this.balls.length; j++) {
        const b = this.balls[j]!;
        if (m.minX[b]! > m.maxX[a]!) break;
        if (proxies.index.keyAt(a) < proxies.index.keyAt(b))
          this.consider(proxies, a, b, false, dt, index, bodies, path, settings);
        else this.consider(proxies, b, a, false, dt, index, bodies, path, settings);
      }
      for (const b of this.planes)
        this.consider(proxies, a, b, true, dt, index, bodies, path, settings);
    }
    return this.hit.time === Infinity ? undefined : this.hit;
  }
  private consider(
    proxies: ColliderStore,
    a: number,
    b: number,
    plane: boolean,
    dt: number,
    index: SparseIndex,
    bodies: SweepMotion,
    path: RotationPath,
    settings: SweepSettings,
  ): void {
    const f = proxies.data.fields,
      m = this.motion.fields;
    if (m.invMass[a]! + m.invMass[b]! === 0 || !proxies.pairAllowed(a, b)) return;
    const ka = proxies.index.keyAt(a),
      kb = proxies.index.keyAt(b);
    const usesSupport =
      proxies.advancedAt(a) ||
      proxies.advancedAt(b) ||
      proxies.aggregateAt(a) ||
      proxies.aggregateAt(b);
    if (!usesSupport && proxies.hooks.subshape && !proxies.hooks.subshape(ka, 0, kb, 0)) return;
    if (usesSupport || proxies.boxAt(a) || proxies.boxAt(b)) {
      const impact = (usesSupport ? this.support : this.convex).search(
        proxies,
        a,
        b,
        index,
        bodies,
        path,
        Math.min(dt, this.hit.time),
        settings,
      );
      if (!impact || !this.earlier(impact.time, ka, kb)) return;
      this.accept(proxies, ka, kb, impact, !!usesSupport);
      return;
    }
    const dx = f.x[b]! - f.x[a]!,
      dy = f.y[b]! - f.y[a]!,
      dz = f.z[b]! - f.z[a]!;
    const vx = m.vx[b]! - m.vx[a]!,
      vy = m.vy[b]! - m.vy[a]!,
      vz = m.vz[b]! - m.vz[a]!;
    const limit = Math.min(dt, this.hit.time);
    let t: number, nx: number, ny: number, nz: number, depth: number;
    if (plane) {
      nx = -f.nx[b]!;
      ny = -f.ny[b]!;
      nz = -f.nz[b]!;
      const vn = vx * nx + vy * ny + vz * nz;
      if (vn >= -1e-12) return;
      const gap = dx * nx + dy * ny + dz * nz - f.radius[a]!;
      t = Math.max(0, -gap / vn);
      if (t > limit) return;
      depth = Math.max(0, -gap);
    } else {
      const r = f.radius[a]! + f.radius[b]!;
      t = roundImpactTime(dx, dy, dz, vx, vy, vz, r, limit);
      if (!Number.isFinite(t)) return;
      const x = dx + vx * t,
        y = dy + vy * t,
        z = dz + vz * t,
        length = Math.hypot(x, y, z);
      if (length === 0) return;
      nx = x / length;
      ny = y / length;
      nz = z / length;
      if (vx * nx + vy * ny + vz * nz >= -1e-12) return;
      depth = Math.max(0, r - length);
    }
    if (!this.earlier(t, ka, kb)) return;
    const hit = this.analytic;
    hit.feature = 0;
    hit.a = ka;
    hit.b = kb;
    hit.nx = nx;
    hit.ny = ny;
    hit.nz = nz;
    hit.depth = depth;
    const ra = f.radius[a]!,
      rb = f.radius[b]!;
    hit.rax = ra * nx;
    hit.ray = ra * ny;
    hit.raz = ra * nz;
    if (plane) {
      hit.rbx = hit.rax - dx - vx * t - depth * nx;
      hit.rby = hit.ray - dy - vy * t - depth * ny;
      hit.rbz = hit.raz - dz - vz * t - depth * nz;
    } else {
      hit.rbx = -rb * nx;
      hit.rby = -rb * ny;
      hit.rbz = -rb * nz;
    }
    proxies.mixContact(a, b, hit);
    this.accept(proxies, ka, kb, { time: t, clamped: false, contacts: [hit] }, false);
  }
  private accept(
    proxies: ColliderStore,
    a: number,
    b: number,
    impact: ConvexImpact,
    alreadyModified: boolean,
  ): void {
    let n = 0;
    for (const p of impact.contacts) {
      const value = alreadyModified ? p : proxies.modified(p);
      if (!value || value.sensor) continue;
      const saved = this.pool[n] ?? (this.pool[n] = createContactGeometry());
      delete saved.material;
      delete saved.restGap;
      Object.assign(saved, value);
      this.hit.contacts[n++] = saved;
    }
    if (!n && !impact.clamped) return;
    this.keyA = a;
    this.keyB = b;
    this.hit.time = impact.time;
    this.hit.clamped = impact.clamped;
    this.hit.contacts.length = n;
  }
  private earlier(t: number, a: number, b: number): boolean {
    return (
      t < this.hit.time ||
      (t === this.hit.time && (a < this.keyA || (a === this.keyA && b < this.keyB)))
    );
  }
}
