import {
  finite,
  nonnegative,
  copyStateValue,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { Vector2, checkVector } from "@ningy/physics-math";
import type { ParticleSystem2D } from "@ningy/physics-particles";
import type { SmoothingKernel2D } from "../kernel/planar.js";
export interface FluidLineOptions {
  readonly normal: Vector2;
  readonly offset: number;
  readonly velocity?: Vector2;
  readonly friction?: number;
  readonly restitution?: number;
}
interface Line {
  normal: Vector2;
  offset: number;
  velocity: Vector2;
  friction?: number;
  restitution: number;
}
export class FluidBoundaries2D {
  private lines: Line[] = [];
  private readonly cap = new Float64Array(2);
  get size(): number {
    return this.lines.length;
  }
  replace(input: readonly FluidLineOptions[]): void {
    this.lines = input.map((o) => {
      const n = Vector2.normalize(o.normal),
        v = o.velocity ?? [0, 0];
      checkVector(v, 2, "wall velocity");
      const e = nonnegative(o.restitution ?? 0, "wall restitution");
      if (e > 1) throw new RangeError("Wall restitution must not exceed one");
      return {
        normal: n,
        velocity: [v[0], v[1]],
        offset: finite(o.offset, "wall offset"),
        restitution: e,
        ...(o.friction === undefined ? {} : { friction: nonnegative(o.friction, "wall friction") }),
      };
    });
  }
  advance(h: number): void {
    for (const p of this.lines) p.offset += h * Vector2.dot(p.normal, p.velocity);
  }
  missing(k: SmoothingKernel2D, x: number, y: number, out: Float64Array): void {
    let open = 1,
      gx = 0,
      gy = 0;
    for (const w of this.lines) {
      const [nx, ny] = w.normal,
        d = x * nx + y * ny - w.offset;
      if (d >= k.h) continue;
      k.writeWallCap(d, this.cap);
      const remain = 1 - this.cap[0]!,
        gradient = this.cap[1]!;
      gx = gx * remain + open * gradient * nx;
      gy = gy * remain + open * gradient * ny;
      open *= remain;
    }
    out[0] = 1 - open;
    out[1] = gx;
    out[2] = gy;
  }
  project(system: ParticleSystem2D, friction: number): void {
    const f = system.data.fields;
    for (const w of this.lines) {
      const [x, y] = w.normal;
      for (let i = 0; i < system.size; i++) {
        if (!f.invMass[i]) continue;
        const depth = f.radius[i]! - (f.x[i]! * x + f.y[i]! * y - w.offset);
        if (depth <= 0) continue;
        f.x[i] = f.x[i]! + depth * x;
        f.y[i] = f.y[i]! + depth * y;
        const vx = f.vx[i]! - w.velocity[0],
          vy = f.vy[i]! - w.velocity[1],
          vn = vx * x + vy * y;
        if (vn >= 0) continue;
        const impulse = -(1 + w.restitution) * vn,
          tangent = -vx * y + vy * x,
          limit = (w.friction ?? friction) * impulse,
          jt = -Math.max(-limit, Math.min(limit, tangent));
        f.vx[i] = f.vx[i]! + impulse * x - jt * y;
        f.vy[i] = f.vy[i]! + impulse * y + jt * x;
      }
    }
  }
  capture(): StateValue {
    return copyStateValue(this.lines);
  }
  restore(raw: unknown): void {
    const lines = stateArray(raw).map((item) => {
      const v = stateRecord(item);
      if (
        typeof v.offset !== "number" ||
        typeof v.restitution !== "number" ||
        (v.friction !== undefined && typeof v.friction !== "number")
      )
        throw new TypeError("Invalid saved fluid line");
      return {
        normal: stateArray(v.normal) as Vector2,
        velocity: stateArray(v.velocity) as Vector2,
        offset: v.offset,
        restitution: v.restitution,
        ...(typeof v.friction === "number" ? { friction: v.friction } : {}),
      };
    });
    for (const line of lines) {
      checkVector(line.normal, 2, "stored normal");
      if (Math.abs(Math.hypot(...line.normal) - 1) > 1e-10)
        throw new RangeError("Stored line normal must be unit");
    }
    this.replace(lines);
    for (let i = 0; i < lines.length; i++) this.lines[i]!.normal = [...lines[i]!.normal];
  }
}
