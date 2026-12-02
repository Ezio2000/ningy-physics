import {
  finite,
  nonnegative,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import { Vector3, checkVector } from "@ningy/physics-math";
import type { ParticleSystem3D } from "@ningy/physics-particles";
import type { SmoothingKernel3D } from "../kernel/radial.js";
export interface FluidPlaneOptions {
  readonly normal: Vector3;
  readonly offset: number;
  readonly velocity?: Vector3;
  readonly friction?: number;
  readonly restitution?: number;
}
interface Plane {
  normal: Vector3;
  offset: number;
  velocity: Vector3;
  friction?: number;
  restitution: number;
}
export class FluidBoundaries {
  private planes: Plane[] = [];
  get size() {
    return this.planes.length;
  }
  replace(input: readonly FluidPlaneOptions[]): void {
    const planes = input.map((o) => {
      const n = Vector3.normalize(o.normal),
        speed = o.velocity ?? [0, 0, 0];
      checkVector(speed, 3, "wall velocity");
      const restitution = nonnegative(o.restitution ?? 0, "wall restitution");
      if (restitution > 1) throw new RangeError("Invalid wall restitution");
      return {
        normal: n,
        offset: finite(o.offset, "wall offset"),
        velocity: [...speed] as Vector3,
        ...(o.friction === undefined ? {} : { friction: nonnegative(o.friction, "wall friction") }),
        restitution,
      };
    });
    this.planes = planes;
  }
  advance(h: number): void {
    for (const p of this.planes) p.offset += h * Vector3.dot(p.normal, p.velocity);
  }
  /** Single-plane kernel cap is exact. A bounded product approximates the union near wall intersections. */
  missing(k: SmoothingKernel3D, x: number, y: number, z: number, out: Float64Array): void {
    let available = 1,
      gx = 0,
      gy = 0,
      gz = 0;
    for (const plane of this.planes) {
      const n = plane.normal,
        d = x * n[0] + y * n[1] + z * n[2] - plane.offset;
      if (d >= k.h) continue;
      const w = k.wall(d),
        next = 1 - w.fraction;
      gx = gx * next + available * w.derivative * n[0];
      gy = gy * next + available * w.derivative * n[1];
      gz = gz * next + available * w.derivative * n[2];
      available *= next;
    }
    out[0] = 1 - available;
    out[1] = gx;
    out[2] = gy;
    out[3] = gz;
  }
  project(system: ParticleSystem3D, defaultFriction = 0.2): void {
    const f = system.data.fields;
    for (const wall of this.planes) {
      const [x, y, z] = wall.normal;
      for (let i = 0; i < system.size; i++) {
        if (!f.invMass[i]) continue;
        const d = f.x[i]! * x + f.y[i]! * y + f.z[i]! * z - wall.offset,
          depth = f.radius[i]! - d;
        if (depth <= 0) continue;
        f.x[i] = f.x[i]! + depth * x;
        f.y[i] = f.y[i]! + depth * y;
        f.z[i] = f.z[i]! + depth * z;
        const rx = f.vx[i]! - wall.velocity[0],
          ry = f.vy[i]! - wall.velocity[1],
          rz = f.vz[i]! - wall.velocity[2],
          vn = rx * x + ry * y + rz * z;
        if (vn >= 0) continue;
        const kick = -(1 + wall.restitution) * vn,
          tx = rx - vn * x,
          ty = ry - vn * y,
          tz = rz - vn * z,
          len = Math.hypot(tx, ty, tz),
          friction = len ? Math.min(1, ((wall.friction ?? defaultFriction) * kick) / len) : 0;
        f.vx[i] = f.vx[i]! + kick * x - friction * tx;
        f.vy[i] = f.vy[i]! + kick * y - friction * ty;
        f.vz[i] = f.vz[i]! + kick * z - friction * tz;
      }
    }
  }
  capture(): StateValue {
    return copyStateValue(this.planes);
  }
  restore(value: unknown): void {
    const planes = stateArray(value).map((item) => {
      const p = stateRecord(item);
      if (
        typeof p.offset !== "number" ||
        (p.friction !== undefined && typeof p.friction !== "number") ||
        typeof p.restitution !== "number"
      )
        throw new TypeError("Invalid fluid plane state");
      const n = stateArray(p.normal) as Vector3,
        v = stateArray(p.velocity) as Vector3;
      checkVector(n, 3, "saved normal");
      checkVector(v, 3, "saved wall speed");
      if (Math.abs(Vector3.length(n) - 1) > 1e-9) throw new RangeError("Invalid saved normal");
      return {
        normal: n,
        velocity: v,
        offset: p.offset,
        ...(p.friction === undefined ? {} : { friction: p.friction }),
        restitution: p.restitution,
      };
    });
    this.replace(planes);
    for (let i = 0; i < planes.length; i++) this.planes[i]!.normal = [...planes[i]!.normal];
  }
}
