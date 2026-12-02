import { boxCorners, rotatingPlaneTime } from "./rotating-plane.js";
import { OrientedBox } from "@ningy/physics-geometry";
import type { SparseIndex } from "@ningy/physics-core";
import { BoxManifold } from "../box/manifold.js";
import {
  createContactGeometry,
  type ColliderStore,
  type ContactGeometry,
} from "../shared/colliders.js";
import type { SweepMotion } from "./linear-sweep.js";

/** Forecasts the same rotation used when committing motion to the world. */
export interface RotationPath {
  hasConstantSpin?(row: number): boolean;
  predictOrientation(row: number, time: number, out: Float64Array): void;
  angularSweepBound(row: number, h: number): number;
}
export interface SweepSettings {
  readonly degenerateGeometryTolerance?: number;
  readonly toiTolerance: number;
  readonly ccdMotionThreshold?: number;
  readonly ccdSlop?: number;
  readonly angularSweepMode?: "continuous" | "linear";
  readonly toiIterations: number;
}
export interface ConvexImpact {
  readonly time: number;
  readonly contacts: readonly ContactGeometry[];
  readonly clamped: boolean;
}
/** Conservative advancement on supporting planes. Failure to converge returns the last safe time. */
export class BoxSweep {
  private readonly planar = [new OrientedBox([1, 1]), new OrientedBox([1, 1])] as const;
  private readonly spatial = [new OrientedBox([1, 1, 1]), new OrientedBox([1, 1, 1])] as const;
  private readonly orientation = new Float64Array(4);
  private readonly surface = new Float64Array(6);
  private readonly manifold = new BoxManifold();
  private readonly point = createContactGeometry();
  private readonly pool = Array.from({ length: 4 }, createContactGeometry);
  private readonly hit = { time: 0, contacts: [] as ContactGeometry[], clamped: false };
  private readonly capture = (p: Readonly<ContactGeometry>) => {
    const copy = this.pool[this.hit.contacts.length]!;
    delete copy.material;
    delete copy.restGap;
    Object.assign(copy, p);
    this.hit.contacts.push(copy);
  };
  private predicted(
    source: OrientedBox | undefined,
    slot: 0 | 1,
    row: number,
    path: RotationPath,
    t: number,
  ): OrientedBox | undefined {
    if (!source || t === 0) return source;
    const box = (source.dimension === 2 ? this.planar : this.spatial)[slot];
    box.half.set(source.half);
    path.predictOrientation(row, t, this.orientation);
    const q = this.orientation;
    box.setQuaternion(q[0]!, q[1]!, q[2]!, q[3]!);
    return box;
  }
  search(
    proxies: ColliderStore,
    a: number,
    b: number,
    index: SparseIndex,
    motion: SweepMotion,
    path: RotationPath,
    limit: number,
    settings: SweepSettings,
  ): ConvexImpact | undefined {
    this.manifold.axisTolerance = settings.degenerateGeometryTolerance ?? 1e-12;
    const f = proxies.data.fields,
      ka = proxies.index.keyAt(a),
      kb = proxies.index.keyAt(b),
      ia = index.rowOf(ka),
      ib = index.rowOf(kb);
    const aa = proxies.boxAt(a),
      bb = proxies.boxAt(b),
      plane = f.radius[b] === 0,
      deltaX = f.x[b]! - f.x[a]!,
      deltaY = f.y[b]! - f.y[a]!,
      deltaZ = f.z[b]! - f.z[a]!;
    const vx = motion.vx[ib]! - motion.vx[ia]!,
      vy = motion.vy[ib]! - motion.vy[ia]!,
      vz = motion.vz ? motion.vz[ib]! - motion.vz[ia]! : 0;
    const angular =
      (aa ? f.radius[a]! * path.angularSweepBound(ia, limit) : 0) +
      (bb ? f.radius[b]! * path.angularSweepBound(ib, limit) : 0);
    const p = this.point,
      hit = this.hit;
    hit.contacts.length = 0;
    hit.clamped = false;
    p.a = ka;
    p.b = kb;
    p.sensor = false;
    proxies.mixContact(a, b, p);
    let t = 0,
      leaving = false;
    if (plane && aa && angular && path.hasConstantSpin?.(ia)) {
      const nx = f.nx[b]!,
        ny = f.ny[b]!,
        nz = f.nz[b]!;
      t = rotatingPlaneTime(
        boxCorners(aa),
        [nx, ny, nz],
        [motion.wx?.[ia] ?? 0, motion.wy?.[ia] ?? 0, motion.wz?.[ia] ?? motion.omega?.[ia] ?? 0],
        -deltaX * nx - deltaY * ny - deltaZ * nz - (settings.ccdSlop ?? 0),
        -vx * nx - vy * ny - vz * nz,
        limit,
      );
      if (!Number.isFinite(t)) return;
    }
    for (let iter = 0; iter < settings.toiIterations; iter++) {
      const boxA = this.predicted(aa, 0, ia, path, t),
        boxB = this.predicted(bb, 1, ib, path, t),
        dx = deltaX + t * vx,
        dy = deltaY + t * vy,
        dz = deltaZ + t * vz;
      let gap: number, nx: number, ny: number, nz: number;
      if (plane) {
        nx = -f.nx[b]!;
        ny = -f.ny[b]!;
        nz = -f.nz[b]!;
        gap = dx * nx + dy * ny + dz * nz - boxA!.projectionRadius(nx, ny, nz);
      } else if (boxA && boxB) {
        gap = this.manifold.separation(boxA, boxB, dx, dy, dz);
        nx = this.manifold.normalX;
        ny = this.manifold.normalY;
        nz = this.manifold.normalZ;
      } else {
        const sign = boxA ? 1 : -1,
          box = boxA ?? boxB!;
        gap = box.surface(sign * dx, sign * dy, sign * dz, this.surface) - f.radius[boxA ? b : a]!;
        nx = sign * this.surface[0]!;
        ny = sign * this.surface[1]!;
        nz = sign * this.surface[2]!;
      }
      if (gap <= settings.toiTolerance) {
        const margin = settings.toiTolerance;
        if (plane) this.manifold.plane(boxA!, dx, dy, dz, -nx, -ny, -nz, p, this.capture, margin);
        else if (boxA && boxB) this.manifold.boxes(boxA, boxB, dx, dy, dz, p, this.capture, margin);
        else if (boxA)
          this.manifold.round(boxA, f.radius[b]!, dx, dy, dz, false, p, this.capture, margin);
        else this.manifold.round(boxB!, f.radius[a]!, -dx, -dy, -dz, true, p, this.capture, margin);
        hit.time = t;
        if (!hit.contacts.length) {
          hit.clamped = true;
          return hit;
        }
        if (leaving || (t === 0 && !approaching(hit.contacts, motion, ia, ib, vx, vy, vz))) {
          if (!angular || t >= limit) return;
          leaving = true;
          hit.contacts.length = 0;
          t = departureProbe(t, limit, angular, settings.toiTolerance);
          continue;
        }
        return hit;
      }
      leaving = false;
      const speed = angular - (vx * nx + vy * ny + vz * nz);
      if (speed <= 0) return undefined;
      let advance = gap / speed;
      if (!plane && !!boxA !== !!boxB) {
        const box = boxA ?? boxB!,
          i = boxA ? ia : ib,
          sign = boxA ? 1 : -1,
          r = f.radius[boxA ? b : a]!;
        if (path.hasConstantSpin?.(i))
          advance = Math.max(
            advance,
            faceTravel(
              box,
              r,
              sign * dx,
              sign * dy,
              sign * dz,
              sign * vx,
              sign * vy,
              sign * vz,
              motion.wx?.[i] ?? 0,
              motion.wy?.[i] ?? 0,
              motion.wz?.[i] ?? motion.omega?.[i] ?? 0,
              limit - t,
            ),
          );
      }
      const next = t + advance;
      if (next > limit) return undefined;
      if (next === t) break;
      t = next;
    }
    hit.time = t;
    hit.clamped = true;
    return hit;
  }
}
/** A ball stays outside a rotating face while its signed gap is positive. Bound its curvature over the remaining step. */
function faceTravel(
  box: OrientedBox,
  r: number,
  x: number,
  y: number,
  z: number,
  vx: number,
  vy: number,
  vz: number,
  wx: number,
  wy: number,
  wz: number,
  h: number,
): number {
  const spin = Math.hypot(wx, wy, wz),
    speed = Math.hypot(vx, vy, vz),
    curvature = spin * spin * (Math.hypot(x, y, z) + speed * h) + 2 * spin * speed;
  let best = 0;
  for (let i = 0; i < box.dimension; i++) {
    const j = 3 * i,
      ax = box.axes[j]!,
      ay = box.axes[j + 1]!,
      az = box.axes[j + 2]!,
      d = ax * x + ay * y + az * z,
      g = Math.abs(d) - box.half[i]! - r;
    if (g <= 0) continue;
    const v =
      Math.sign(d) *
      (ax * vx +
        ay * vy +
        az * vz +
        (wy * az - wz * ay) * x +
        (wz * ax - wx * az) * y +
        (wx * ay - wy * ax) * z);
    const root = Math.sqrt(v * v + 2 * curvature * g);
    best = Math.max(
      best,
      curvature
        ? v >= 0
          ? (v + root) / curvature
          : (2 * g) / (root - v)
        : v < 0
          ? -g / v
          : Infinity,
    );
  }
  return best;
}
/** Probe a touching pair outward until it separates enough for conservative advancement to resume. */
export function departureProbe(
  t: number,
  limit: number,
  angularSpeed: number,
  tolerance: number,
): number {
  const first = Math.max(limit * 1e-6, (2 * tolerance) / angularSpeed);
  return Math.min(limit, t + Math.min(Math.max(first, t), limit / 32));
}
export function approaching(
  points: readonly ContactGeometry[],
  f: SweepMotion,
  a: number,
  b: number,
  vx: number,
  vy: number,
  vz: number,
): boolean {
  const ax = f.wx?.[a] ?? 0,
    ay = f.wy?.[a] ?? 0,
    az = f.wz?.[a] ?? f.omega?.[a] ?? 0,
    bx = f.wx?.[b] ?? 0,
    by = f.wy?.[b] ?? 0,
    bz = f.wz?.[b] ?? f.omega?.[b] ?? 0;
  for (const p of points) {
    const x = vx + by * p.rbz - bz * p.rby - ay * p.raz + az * p.ray,
      y = vy + bz * p.rbx - bx * p.rbz - az * p.rax + ax * p.raz,
      z = vz + bx * p.rby - by * p.rbx - ax * p.ray + ay * p.rax;
    if (x * p.nx + y * p.ny + z * p.nz < -1e-9) return true;
  }
  return false;
}
