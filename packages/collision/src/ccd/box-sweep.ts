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
  predictOrientation(row: number, time: number, out: Float64Array): void;
  angularSweepBound(row: number, h: number): number;
}
export interface SweepSettings {
  readonly toiTolerance: number;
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
    p.friction = Math.sqrt(f.friction[a]!) * Math.sqrt(f.friction[b]!);
    p.restitution = Math.max(f.restitution[a]!, f.restitution[b]!);
    let t = 0;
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
        if (t === 0 && !this.approaching(hit.contacts, motion, ia, ib, vx, vy, vz))
          return undefined;
        return hit;
      }
      const speed = angular - (vx * nx + vy * ny + vz * nz);
      if (speed <= 0) return undefined;
      const next = t + gap / speed;
      if (next > limit) return undefined;
      if (next === t) break;
      t = next;
    }
    hit.time = t;
    hit.clamped = true;
    return hit;
  }
  private approaching(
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
}
