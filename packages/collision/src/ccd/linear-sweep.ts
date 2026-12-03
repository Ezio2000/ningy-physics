import { continuousRule } from "./dispatched-sweep.js";
import type { RealArray } from "@ningy/physics-core";
import { SupportSweep } from "./support-sweep.js";
import { BoxSweep, type RotationPath, type SweepSettings, type ConvexImpact } from "./box-sweep.js";
import type { SparseIndex } from "@ningy/physics-core";
import { booleanParameter, enumParameter, numberParameter } from "@ningy/physics-config";
import { Float64Columns } from "@ningy/physics-memory";
import {
  createContactGeometry,
  type ColliderStore,
  type ContactGeometry,
} from "../shared/colliders.js";

import { motionParameters, type MotionQualities, type CcdMode } from "./motion-quality.js";
export const ccdParameters = {
  ccdMode: motionParameters.ccdMode,
  ccdMotionThreshold: motionParameters.ccdMotionThreshold,
  ccdEnabled: booleanParameter(true, { description: "Enable continuous collision processing" }),
  ccdSlop: numberParameter(0, 0, 1e3, {
    description: "Contact clearance for continuous impact",
    unit: "m",
  }),
  speculativeContactDistance: numberParameter(0, 0, 1e3, {
    description: "Additional normal clearance for a predicted impact",
    unit: "m",
  }),
  ccdSubsteps: numberParameter(
    1,
    1,
    64,
    { description: "Continuous collision substeps per ordinary substep" },
    "integer",
  ),
  angularSweepMode: enumParameter(["continuous", "linear"] as const, "continuous", {
    description: "Include rotation in continuous casts",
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
  readonly vx: RealArray;
  readonly vy: RealArray;
  readonly vz?: RealArray;
  readonly invMass: RealArray;
  readonly omega?: RealArray;
  readonly wx?: RealArray;
  readonly wy?: RealArray;
  readonly wz?: RealArray;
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
  // closing² − v²·gap rewritten as v²r² − |d×v|² (Lagrange identity): the direct form cancels
  // catastrophically when |d| ≫ r, rounding a head-on impact to a tangent miss.
  const cx = dy * vz - dz * vy,
    cy = dz * vx - dx * vz,
    cz = dx * vy - dy * vx,
    disc = (vx * vx + vy * vy + vz * vz) * r * r - (cx * cx + cy * cy + cz * cz);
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

  needsAngularSweep = false;
  private collect: ((impact: ConvexImpact) => void) | undefined;
  private selection:
    { global: CcdMode; query: "sweep" | "speculative"; qualities: MotionQualities } | undefined;
  first(
    proxies: ColliderStore,
    index: SparseIndex,
    bodies: SweepMotion,
    dt: number,
    path: RotationPath,
    settings: SweepSettings,
    selection?: { global: CcdMode; query: "sweep" | "speculative"; qualities: MotionQualities },
    collect?: (impact: ConvexImpact) => void,
  ): ConvexImpact | undefined {
    this.needsAngularSweep = false;
    this.collect = collect;
    this.selection = selection;
    if (settings.angularSweepMode === "linear") {
      const source = path;
      path = {
        angularSweepBound: () => 0,
        predictOrientation: (i, _t, q) => source.predictOrientation(i, 0, q),
      };
    }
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
        r =
          Math.max(
            f.radius[i]!,
            selection?.qualities.get(proxies.index.keyAt(i))?.sweptRadius ?? 0,
          ) + (f.radius[i] ? (settings.ccdSlop ?? 0) : 0);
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
    this.collect = undefined;
    this.selection = undefined;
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
    const select = this.selection,
      qa = select?.qualities.get(ka),
      qb = select?.qualities.get(kb);
    const ra = qa?.sweptRadius || f.radius[a]!,
      rb = qb?.sweptRadius || f.radius[b]!;
    const spinA =
      !qa?.sweptRadius && (proxies.boxAt(a) || proxies.advancedAt(a) || proxies.aggregateAt(a))
        ? path.angularSweepBound(index.rowOf(ka), dt) * ra
        : 0;
    const spinB =
      !qb?.sweptRadius && (proxies.boxAt(b) || proxies.advancedAt(b) || proxies.aggregateAt(b))
        ? path.angularSweepBound(index.rowOf(kb), dt) * rb
        : 0;
    const travel =
      dt *
      (Math.hypot(m.vx[b]! - m.vx[a]!, m.vy[b]! - m.vy[a]!, m.vz[b]! - m.vz[a]!) + spinA + spinB);
    if (select) {
      const ma =
        proxies.motionAt(a) !== 0 &&
        travel >= (qa?.ccdMotionThreshold ?? settings.ccdMotionThreshold ?? 0)
          ? (qa?.ccdMode ?? select.global)
          : "discrete";
      const mb =
        proxies.motionAt(b) !== 0 &&
        travel >= (qb?.ccdMotionThreshold ?? settings.ccdMotionThreshold ?? 0)
          ? (qb?.ccdMode ?? select.global)
          : "discrete";
      const mode =
        ma === "sweep" || mb === "sweep"
          ? "sweep"
          : ma === "speculative" || mb === "speculative"
            ? spinA + spinB > 0
              ? "sweep"
              : "speculative"
            : "discrete";
      if ((ma === "speculative" || mb === "speculative") && spinA + spinB > 0)
        this.needsAngularSweep = true;
      if (mode !== select.query) return;
    }
    const overrideA = select?.qualities.sphere(ka),
      overrideB = select?.qualities.sphere(kb);
    if (overrideA) {
      overrideA.x = f.x[a]!;
      overrideA.y = f.y[a]!;
      overrideA.z = f.z[a]!;
    }
    if (overrideB) {
      overrideB.x = f.x[b]!;
      overrideB.y = f.y[b]!;
      overrideB.z = f.z[b]!;
    }
    const usesSupport =
      !!overrideA ||
      !!overrideB ||
      proxies.advancedAt(a) ||
      proxies.advancedAt(b) ||
      proxies.aggregateAt(a) ||
      proxies.aggregateAt(b);
    if (!usesSupport && proxies.hooks.subshape && !proxies.hooks.subshape(ka, 0, kb, 0)) return;
    const custom =
      !overrideA && !overrideB
        ? proxies.dispatch?.match(proxies.shapeType(a), proxies.shapeType(b))
        : undefined;
    if (custom) {
      const result = continuousRule(
        custom,
        proxies,
        a,
        b,
        index,
        bodies,
        path,
        Math.min(dt, this.hit.time),
        settings,
      );
      if (result && this.earlier(result.time, ka, kb)) this.accept(proxies, ka, kb, result, false);
      return;
    }
    if (usesSupport || proxies.boxAt(a) || proxies.boxAt(b)) {
      const impact = (usesSupport ? this.support : this.convex).search(
        proxies,
        a,
        b,
        index,
        bodies,
        path,
        Math.min(dt, this.hit.time),
        settings.ccdSlop
          ? { ...settings, toiTolerance: settings.ccdSlop + settings.toiTolerance }
          : settings,
        overrideA,
        overrideB,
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
      const gap = dx * nx + dy * ny + dz * nz - ra - (settings.ccdSlop ?? 0);
      t = Math.max(0, -gap / vn);
      if (t > limit) return;
      depth = Math.max(0, -gap);
    } else {
      const r = ra + rb + (settings.ccdSlop ?? 0);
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
    if (this.collect) {
      this.collect(this.hit);
      this.hit.time = Infinity;
    }
  }
  private earlier(t: number, a: number, b: number): boolean {
    return (
      t < this.hit.time ||
      (t === this.hit.time && (a < this.keyA || (a === this.keyA && b < this.keyB)))
    );
  }
}
