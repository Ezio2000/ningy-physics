import type { RealArray } from "@ningy/physics-core";
import {
  copyStateValue,
  stateArray,
  stateRecord,
  type SparseIndex,
  type StateValue,
} from "@ningy/physics-core";
import { enumParameter } from "@ningy/physics-config";
import { OdeIntegrator, type Derivative } from "@ningy/physics-math";
import { Float64Columns } from "@ningy/physics-memory";
import { ForceFields } from "../field/fields.js";
import { DYNAMIC } from "../shared/body.js";
export const integratorParameters = {
  integrator: enumParameter(
    [
      "semi-implicit-euler",
      "explicit-euler",
      "verlet",
      "velocity-verlet",
      "rk4",
      "custom",
    ] as const,
    "semi-implicit-euler",
    { description: "Translational integration method", updatePolicy: "next-step" },
  ),
};
export type IntegrationMethod = typeof integratorParameters.integrator.defaultValue;
export interface MotionIntegrator {
  readonly name: string;
  /** State is [local displacement xyz, velocity xyz]. Write the six end values, using the supplied derivative. */
  advance(
    time: number,
    dt: number,
    start: Readonly<Float64Array>,
    derivative: Derivative,
    end: Float64Array,
  ): void;
}
interface Columns {
  readonly x: RealArray;
  readonly y: RealArray;
  readonly z?: RealArray;
  readonly vx: RealArray;
  readonly vy: RealArray;
  readonly vz?: RealArray;
  readonly fx: RealArray;
  readonly fy: RealArray;
  readonly fz?: RealArray;
  readonly motion: RealArray;
  readonly invMass: RealArray;
  readonly gravityFactor: RealArray;
  readonly linearDamping: RealArray;
  readonly sleeping: RealArray;
}
interface History {
  h: number;
  displacement: number[];
  end: number[];
  velocity: number[];
}
/** Separates the displacement velocity used by sweeps from the end velocity of the selected integrator. */
export class RigidTrajectory<V extends readonly number[]> {
  private readonly ode = new OdeIntegrator(6);
  private readonly start = new Float64Array(6);
  private readonly end = new Float64Array(6);
  private readonly work = new Float64Array(6);
  private readonly k1 = new Float64Array(6);
  private readonly k2 = new Float64Array(6);
  private readonly base = new Float64Array(3);
  private readonly external = new Float64Array(3);
  private readonly acceleration = new Float64Array(3);
  private damping = 0;
  private readonly sample = {
    time: 0,
    body: 0,
    mass: 1,
    gravityFactor: 1,
    position: new Float64Array(3),
    velocity: new Float64Array(3),
  };
  private readonly saved = new Float64Columns(["cx", "cy", "cz", "vx", "vy", "vz", "active"]);
  private history = new Map<number, History>();
  private lastMethod: IntegrationMethod = "semi-implicit-euler";
  private pending = false;
  constructor(
    readonly fields: ForceFields<V>,
    readonly custom?: MotionIntegrator,
  ) {
    if (custom && !custom.name) throw new RangeError("Custom integrator needs a stable name");
  }
  private readonly derivative: Derivative = (t, y, out) => {
    const s = this.sample;
    s.time = t;
    for (let k = 0; k < 3; k++) {
      s.position[k] = this.base[k]! + y[k]!;
      s.velocity[k] = y[3 + k]!;
      out[k] = y[k + 3]!;
      this.acceleration[k] = this.external[k]!;
    }
    this.fields.accumulate(s, this.acceleration);
    for (let k = 0; k < 3; k++) out[3 + k] = this.acceleration[k]! - this.damping * y[3 + k]!;
  };
  check(method: IntegrationMethod): void {
    if (method === "custom" && !this.custom)
      throw new Error("World requires a custom motion integrator");
  }
  begin(
    method: IntegrationMethod,
    f: Columns,
    index: SparseIndex,
    time: number,
    h: number,
    gravity: V,
  ): boolean {
    this.check(method);
    if (method !== this.lastMethod) {
      this.history.clear();
      this.lastMethod = method;
    }
    this.pending = method !== "semi-implicit-euler" || this.fields.size > 0;
    if (!this.pending) return false;
    while (this.saved.size < index.size) this.saved.append();
    const d = this.saved.fields,
      s = this.sample,
      start = this.start,
      end = this.end,
      k1 = this.k1,
      k2 = this.k2;
    for (let i = 0; i < index.size; i++) {
      d.active[i] = Number(f.motion[i] === DYNAMIC && !f.sleeping[i]);
      if (!d.active[i]) continue;
      s.body = index.keyAt(i);
      s.mass = 1 / f.invMass[i]!;
      s.gravityFactor = f.gravityFactor[i]!;
      this.damping = f.linearDamping[i]!;
      this.base[0] = f.x[i]!;
      this.base[1] = f.y[i]!;
      this.base[2] = f.z?.[i] ?? 0;
      this.external[0] = gravity[0]! * s.gravityFactor + f.fx[i]! * f.invMass[i]!;
      this.external[1] = gravity[1]! * s.gravityFactor + f.fy[i]! * f.invMass[i]!;
      this.external[2] = (gravity[2] ?? 0) * s.gravityFactor + (f.fz?.[i] ?? 0) * f.invMass[i]!;
      start[0] = start[1] = start[2] = 0;
      start[3] = f.vx[i]!;
      start[4] = f.vy[i]!;
      start[5] = f.vz?.[i] ?? 0;
      if (method === "custom") {
        this.custom!.advance(time, h, start, this.derivative, end);
        for (const v of end)
          if (!Number.isFinite(v))
            throw new RangeError("Custom integrator wrote a nonfinite state");
      } else if (method === "rk4" || method === "explicit-euler")
        this.ode.step(method === "rk4" ? "rk4" : "euler", time, h, start, this.derivative, end);
      else {
        this.derivative(time, start, k1);
        if (method === "semi-implicit-euler") {
          const damping = Math.exp(-this.damping * h);
          for (let k = 0; k < 3; k++) {
            end[3 + k] =
              (start[3 + k]! + h * (k1[3 + k]! + this.damping * start[3 + k]!)) * damping;
            end[k] = h * end[3 + k]!;
          }
        } else {
          const hist = method === "verlet" ? this.history.get(s.body) : undefined,
            continuous = hist && hist.end.every((x, k) => x === this.base[k]);
          for (let k = 0; k < 3; k++) {
            const a = k1[3 + k]!,
              v = start[3 + k]!;
            this.work[k] = continuous
              ? h *
                (hist.displacement[k]! / hist.h + v - hist.velocity[k]! + 0.5 * (hist.h + h) * a)
              : h * (v + 0.5 * h * a);
            this.work[3 + k] = v + h * a;
          }
          this.derivative(time + h, this.work, k2);
          for (let k = 0; k < 3; k++) {
            end[k] = this.work[k]!;
            end[k + 3] =
              method === "verlet"
                ? end[k]! / h + 0.5 * h * k2[k + 3]!
                : start[k + 3]! + 0.5 * h * (k1[k + 3]! + k2[k + 3]!);
          }
        }
      }
      if (this.fields.dimension === 2 && (Math.abs(end[2]!) > 1e-14 || Math.abs(end[5]!) > 1e-14))
        throw new RangeError("Planar integrator generated out-of-plane motion");
      d.vx[i] = f.vx[i] = end[0]! / h;
      d.vy[i] = f.vy[i] = end[1]! / h;
      d.vz[i] = end[2]! / h;
      if (f.vz) f.vz[i] = d.vz[i]!;
      d.cx[i] = end[3]! - d.vx[i]!;
      d.cy[i] = end[4]! - d.vy[i]!;
      d.cz[i] = end[5]! - d.vz[i]!;
    }
    return true;
  }
  finish(f: Columns, index: SparseIndex, h: number): void {
    if (!this.pending) return;
    this.pending = false;
    const d = this.saved.fields;
    for (let i = 0; i < index.size; i++)
      if (d.active[i]) {
        const key = index.keyAt(i),
          hit = f.vx[i] !== d.vx[i] || f.vy[i] !== d.vy[i] || (f.vz?.[i] ?? 0) !== d.vz[i];
        f.vx[i] = f.vx[i]! + d.cx[i]!;
        f.vy[i] = f.vy[i]! + d.cy[i]!;
        if (f.vz) f.vz[i] = f.vz[i]! + d.cz[i]!;
        if (this.lastMethod === "verlet") {
          if (hit) {
            this.history.delete(key);
            continue;
          }
          const record = this.history.get(key) ?? {
            h,
            displacement: [0, 0, 0],
            end: [0, 0, 0],
            velocity: [0, 0, 0],
          };
          record.h = h;
          record.displacement[0] = h * d.vx[i]!;
          record.displacement[1] = h * d.vy[i]!;
          record.displacement[2] = h * d.vz[i]!;
          record.end[0] = f.x[i]!;
          record.end[1] = f.y[i]!;
          record.end[2] = f.z?.[i] ?? 0;
          record.velocity[0] = f.vx[i]!;
          record.velocity[1] = f.vy[i]!;
          record.velocity[2] = f.vz?.[i] ?? 0;
          this.history.set(key, record);
        }
      }
  }
  forget(key: number): void {
    this.history.delete(key);
  }
  capture(): StateValue {
    return copyStateValue({
      method: this.lastMethod,
      custom: this.custom?.name ?? null,
      fields: this.fields.snapshot(),
      history: [...this.history].map(([key, h]) => ({ key, ...h })),
    });
  }
  load(input: unknown, validate: (key: number) => void): void {
    const s = stateRecord(input),
      method = integratorParameters.integrator.parse(s.method);
    if (s.custom !== (this.custom?.name ?? null))
      throw new Error("Custom integrator does not match archive");
    const next = new Map<number, History>();
    for (const raw of stateArray(s.history)) {
      const rec = stateRecord(raw);
      if (
        typeof rec.key !== "number" ||
        !Number.isSafeInteger(rec.key) ||
        next.has(rec.key) ||
        typeof rec.h !== "number" ||
        !Number.isFinite(rec.h) ||
        rec.h <= 0 ||
        method !== "verlet"
      )
        throw new TypeError("Invalid Verlet history");
      validate(rec.key);
      const triple = (v: unknown) => {
        const a = stateArray(v);
        if (a.length !== 3 || a.some((x) => typeof x !== "number" || !Number.isFinite(x)))
          throw new RangeError("Invalid Verlet vector");
        return [...a] as number[];
      };
      next.set(rec.key, {
        h: rec.h,
        displacement: triple(rec.displacement),
        end: triple(rec.end),
        velocity: triple(rec.velocity),
      });
    }
    this.fields.restore(s.fields);
    this.check(method);
    this.lastMethod = method;
    this.history = next;
  }
}
