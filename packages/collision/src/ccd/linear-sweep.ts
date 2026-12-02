import type { SparseIndex } from "@ningy/physics-core";
import { enumParameter, numberParameter } from "@ningy/physics-config";
import { Float64Columns } from "@ningy/physics-memory";
import type { ColliderStore, ContactGeometry } from "../shared/colliders.js";

export const ccdParameters = {
  ccdMode: enumParameter(["discrete", "sweep"] as const, "discrete", {
    description: "Linear CCD strategy",
  }),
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
}
export interface LinearImpact {
  readonly time: number;
  readonly contact: Readonly<ContactGeometry>;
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
  private readonly hit = {
    time: Infinity,
    contact: {
      a: 0,
      b: 0,
      nx: 0,
      ny: 0,
      nz: 0,
      depth: 0,
      feature: 0,
      rax: 0,
      ray: 0,
      raz: 0,
      rbx: 0,
      rby: 0,
      rbz: 0,
      friction: 0,
      restitution: 0,
      sensor: false,
    },
  };

  first(
    proxies: ColliderStore,
    index: SparseIndex,
    bodies: SweepMotion,
    dt: number,
  ): LinearImpact | undefined {
    const f = proxies.data.fields;
    this.balls.length = 0;
    this.planes.length = 0;
    this.hit.time = Infinity;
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
          this.consider(proxies, a, b, false, dt);
        else this.consider(proxies, b, a, false, dt);
      }
      for (const b of this.planes) this.consider(proxies, a, b, true, dt);
    }
    return this.hit.time === Infinity ? undefined : this.hit;
  }
  private consider(proxies: ColliderStore, a: number, b: number, plane: boolean, dt: number): void {
    const f = proxies.data.fields,
      m = this.motion.fields;
    if (
      m.invMass[a]! + m.invMass[b]! === 0 ||
      !(f.layer[a]! & f.mask[b]!) ||
      !(f.layer[b]! & f.mask[a]!)
    )
      return;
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
    const ka = proxies.index.keyAt(a),
      kb = proxies.index.keyAt(b),
      hit = this.hit.contact;
    if (t === this.hit.time && (ka > hit.a || (ka === hit.a && kb >= hit.b))) return;
    this.hit.time = t;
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
    hit.friction = Math.sqrt(f.friction[a]!) * Math.sqrt(f.friction[b]!);
    hit.restitution = Math.max(f.restitution[a]!, f.restitution[b]!);
  }
}
