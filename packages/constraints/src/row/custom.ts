import {
  HandleTable,
  copyStateValue,
  integer,
  positive,
  stateArray,
  stateRecord,
  type SparseIndex,
  type StateValue,
} from "@ningy/physics-core";
import {
  checkVector,
  Transform3D,
  Vector3,
  type Transform3D as Pose,
  type Vector3 as Vec,
} from "@ningy/physics-math";
import { ConstraintRows, type Jacobian } from "./rows.js";
import type { JointHandle } from "../joint/frame-store.js";
const zero: Vec = [0, 0, 0],
  identity = [0, 0, 0, 1] as const;
export interface CustomRow extends Jacobian {
  readonly channel: number;
  readonly error?: number;
  readonly velocity?: number;
  readonly lower?: number;
  readonly upper?: number;
  readonly softness?: number;
  readonly positional?: boolean;
}
export interface ConstraintContext {
  readonly dimension: 2 | 3;
  readonly dt: number;
  readonly poseA: Pose;
  readonly poseB: Pose;
  readonly centerA: Vec;
  readonly centerB: Vec;
}
type Build = (ctx: ConstraintContext, emit: (row: CustomRow) => void) => void;
interface Recipe {
  readonly version: number;
  build(source: StateValue): Build;
}
/** Installed rules parse their portable parameters once. Each generated row is checked at the extension boundary. */
export class ConstraintRegistry {
  /** Copy the registered definitions. Each world builds its own execution state. */
  fork(): ConstraintRegistry {
    const next = new ConstraintRegistry();
    for (const [k, v] of this.types) next.types.set(k, v);
    return next;
  }
  private readonly types = new Map<string, Recipe>();
  register<P>(
    name: string,
    version: number,
    parse: (raw: unknown) => P,
    rows: (parameters: P, ctx: ConstraintContext, emit: (row: CustomRow) => void) => void,
  ): void {
    if (!name || this.types.has(name)) throw new Error("Duplicate or empty constraint type");
    integer(version, 1, 0x7fffffff, "constraint version");
    this.types.set(name, {
      version,
      build(raw) {
        const p = parse(copyStateValue(raw));
        return (ctx, emit) => rows(p, ctx, emit);
      },
    });
  }
  require(name: string): Recipe {
    const r = this.types.get(name);
    if (!r) throw new RangeError("Missing constraint type " + name);
    return r;
  }
}
export interface CustomConstraintOptions {
  readonly type: string;
  readonly parameters: StateValue;
  readonly breakForce?: number;
  readonly breakTorque?: number;
  readonly driven?: boolean;
}
interface Entry {
  a: number;
  b: number;
  type: string;
  version: number;
  source: StateValue;
  build: Build;
  breakForce: number;
  breakTorque: number;
  driven: boolean;
  warm: Map<number, number>;
  originA: Vec;
  originB: Vec;
  force: [number, number, number];
  torque: [number, number, number];
  error: number;
}
function vector(v: unknown): Vec {
  const n = stateArray(v) as Vec;
  checkVector(n, 3, "constraint vector");
  return [...n];
}
export class CustomConstraints {
  private entries = new Map<number, Entry>();
  constructor(
    readonly types: ConstraintRegistry,
    private readonly handles: HandleTable<"joint">,
    private readonly dimension: 2 | 3,
  ) {}
  private entry(a: number, b: number, o: CustomConstraintOptions): Entry {
    if (a === b) throw new RangeError("Constraint endpoints must differ");
    const type = this.types.require(o.type),
      source = copyStateValue(o.parameters),
      build = type.build(source);
    if (o.driven !== undefined && typeof o.driven !== "boolean")
      throw new TypeError("Invalid driven flag");
    return {
      a,
      b,
      type: o.type,
      version: type.version,
      source,
      build,
      breakForce: o.breakForce === undefined ? Infinity : positive(o.breakForce, "break force"),
      breakTorque: o.breakTorque === undefined ? Infinity : positive(o.breakTorque, "break torque"),
      driven: o.driven ?? false,
      warm: new Map(),
      originA: zero,
      originB: zero,
      force: [0, 0, 0],
      torque: [0, 0, 0],
      error: 0,
    };
  }
  create(a: number, b: number, o: CustomConstraintOptions): JointHandle {
    const s = this.entry(a, b, o),
      id = this.handles.allocate();
    this.entries.set(id.index, s);
    return id;
  }
  has(id: JointHandle): boolean {
    return this.handles.has(id) && this.entries.has(id.index);
  }
  private get(id: JointHandle): Entry {
    const s = this.entries.get(this.handles.require(id));
    if (!s) throw new RangeError("Not a custom constraint");
    return s;
  }
  configure(id: JointHandle, source: StateValue): void {
    const e = this.get(id),
      raw = copyStateValue(source),
      build = this.types.require(e.type).build(raw);
    e.source = raw;
    e.build = build;
    e.warm.clear();
  }
  destroy(id: JointHandle): void {
    this.get(id);
    this.entries.delete(id.index);
    this.handles.release(id);
  }
  forget(key: number): void {
    for (const [slot, e] of this.entries)
      if (e.a === key || e.b === key) this.destroy(this.handles.at(slot)!);
  }
  get size(): number {
    return this.entries.size;
  }
  get maximumError(): number {
    let error = 0;
    for (const e of this.entries.values()) error = Math.max(error, e.error);
    return error;
  }
  slotsInUse(): number[] {
    return [...this.entries.keys()];
  }
  endpoints(id: JointHandle): readonly [number, number] {
    const e = this.get(id);
    return [e.a, e.b];
  }
  feedback(id: JointHandle) {
    const e = this.get(id);
    return {
      force: [...e.force] as Vec,
      torque: [...e.torque] as Vec,
      coordinates: [] as number[],
      error: e.error,
    };
  }
  localFrames(id: JointHandle) {
    const e = this.get(id);
    return {
      kind: e.type,
      frameA: { position: e.originA, orientation: identity },
      frameB: { position: e.originB, orientation: identity },
    };
  }
  shiftCenter(key: number, delta: Vec): void {
    for (const e of this.entries.values()) {
      if (e.a === key) e.originA = Vector3.subtract(e.originA, delta);
      if (e.b === key) e.originB = Vector3.subtract(e.originB, delta);
    }
  }
  edges(fn: (a: number, b: number, driven: boolean) => void): void {
    for (const e of this.entries.values()) fn(e.a, e.b, e.driven);
  }
  appendRows(
    batch: ConstraintRows,
    index: SparseIndex,
    pose: (i: number) => Pose,
    dt: number,
    bias: number,
    maxBias: number,
  ): void {
    for (const [slot, e] of this.entries) {
      const a = index.rowOf(e.a),
        b = index.rowOf(e.b),
        pa = pose(a),
        pb = pose(b),
        ctx = {
          dimension: this.dimension,
          dt,
          centerA: pa.position,
          centerB: pb.position,
          poseA: { ...pa, position: Transform3D.point(pa, e.originA) },
          poseB: { ...pb, position: Transform3D.point(pb, e.originB) },
        };
      const used = new Set<number>();
      e.error = 0;
      e.build(ctx, (row) => {
        if (used.has(row.channel)) throw new RangeError("Duplicate custom constraint channel");
        used.add(row.channel);
        if (
          this.dimension === 2 &&
          (row.linearA[2] ||
            row.linearB[2] ||
            row.angularA[0] ||
            row.angularA[1] ||
            row.angularB[0] ||
            row.angularB[1])
        )
          throw new RangeError("Spatial Jacobian in a planar constraint");
        const error = row.error ?? 0,
          positional = row.positional ?? row.error !== undefined;
        const target =
          (row.velocity ?? 0) -
          (positional ? Math.max(-maxBias, Math.min(maxBias, (bias * error) / dt)) : 0);
        batch.add({
          ...row,
          a,
          b,
          joint: slot,
          error,
          target,
          lower: row.lower ?? -Infinity,
          upper: row.upper ?? Infinity,
          softness: row.softness ?? 0,
          impulse: e.warm.get(row.channel) ?? 0,
          positional,
        });
        e.error = Math.max(e.error, Math.abs(error));
      });
    }
  }
  finish(rows: ConstraintRows, dt: number, start: number): void {
    for (const e of this.entries.values()) {
      e.warm.clear();
      e.force.fill(0);
      e.torque.fill(0);
    }
    const f = rows.data.fields;
    for (let i = start; i < rows.size; i++) {
      const e = this.entries.get(f.joint[i]!)!,
        j = f.impulse[i]!,
        s = j / dt;
      e.warm.set(f.channel[i]!, j);
      e.force[0] += s * f.lbx[i]!;
      e.force[1] += s * f.lby[i]!;
      e.force[2] += s * f.lbz[i]!;
      e.torque[0] += s * f.abx[i]!;
      e.torque[1] += s * f.aby[i]!;
      e.torque[2] += s * f.abz[i]!;
    }
    for (const [slot, e] of this.entries)
      if (Math.hypot(...e.force) > e.breakForce || Math.hypot(...e.torque) > e.breakTorque)
        this.destroy(this.handles.at(slot)!);
  }
  capture(): StateValue {
    return [...this.entries].map(([slot, e]) =>
      copyStateValue({
        slot,
        a: e.a,
        b: e.b,
        type: e.type,
        version: e.version,
        parameters: e.source,
        driven: e.driven,
        ...(Number.isFinite(e.breakForce) ? { breakForce: e.breakForce } : {}),
        ...(Number.isFinite(e.breakTorque) ? { breakTorque: e.breakTorque } : {}),
        originA: e.originA,
        originB: e.originB,
        warm: [...e.warm],
        force: e.force,
        torque: e.torque,
        error: e.error,
      }),
    );
  }
  load(data: unknown, validate: (key: number) => void): void {
    for (const raw of stateArray(data)) {
      const r = stateRecord(raw),
        id = r.slot;
      if (
        typeof id !== "number" ||
        !this.handles.at(id) ||
        this.entries.has(id) ||
        typeof r.a !== "number" ||
        typeof r.b !== "number" ||
        typeof r.type !== "string" ||
        r.version !== this.types.require(r.type).version
      )
        throw new RangeError("Invalid or incompatible custom constraint");
      validate(r.a);
      validate(r.b);
      const e = this.entry(r.a, r.b, {
        ...r,
        type: r.type,
        parameters: copyStateValue(r.parameters),
      });
      e.originA = vector(r.originA);
      e.originB = vector(r.originB);
      e.force = [...vector(r.force)];
      e.torque = [...vector(r.torque)];
      if (typeof r.error !== "number" || !Number.isFinite(r.error) || r.error < 0)
        throw new RangeError("Invalid constraint error");
      e.error = r.error;
      for (const item of stateArray(r.warm)) {
        const [key, v] = stateArray(item);
        if (
          typeof key !== "number" ||
          !Number.isSafeInteger(key) ||
          key < 0 ||
          typeof v !== "number" ||
          !Number.isFinite(v) ||
          e.warm.has(key)
        )
          throw new RangeError("Invalid constraint warm start");
        e.warm.set(key, v);
      }
      this.entries.set(id, e);
    }
  }
}
