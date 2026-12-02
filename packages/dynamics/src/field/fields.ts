import {
  copyStateValue,
  finite,
  nonnegative,
  positive,
  stateRecord,
  stateArray,
  type StateValue,
} from "@ningy/physics-core";
import { checkVector, Vector3 } from "@ningy/physics-math";
export type FieldDefinition<V extends readonly number[]> =
  | { readonly kind: "uniform-gravity"; readonly acceleration: V }
  | { readonly kind: "directional"; readonly force: V }
  | {
      readonly kind: "point-gravity";
      readonly center: V;
      readonly gravitationalParameter: number;
      readonly softening?: number;
    }
  | { readonly kind: "radial"; readonly center: V; readonly radius: number; readonly force: number }
  | {
      readonly kind: "vortex";
      readonly center: V;
      readonly axis?: Vector3;
      readonly strength: number;
      readonly radius: number;
    }
  | { readonly kind: "wind"; readonly velocity: V; readonly coefficient: number }
  | { readonly kind: "drag"; readonly linear?: number; readonly quadratic?: number }
  | {
      readonly kind: "buoyancy";
      readonly normal: V;
      readonly offset: number;
      readonly density: number;
      readonly volume: number;
      readonly depth: number;
      readonly acceleration: V;
    };
export interface FieldSample {
  readonly time: number;
  readonly body: number;
  readonly mass: number;
  readonly gravityFactor: number;
  readonly position: Readonly<Float64Array>;
  readonly velocity: Readonly<Float64Array>;
}
export interface ForceField {
  accumulate(sample: FieldSample, acceleration: Float64Array): void;
  capture(): StateValue;
}
export type FieldFactory = (state: StateValue, dimension: 2 | 3) => ForceField;
/** Named executable factories are supplied by the application when restoring custom fields. */
export class ForceFieldRegistry {
  /** Copy the registered definitions. Each world builds its own execution state. */
  fork(): ForceFieldRegistry {
    const next = new ForceFieldRegistry();
    for (const [k, v] of this.factories) next.factories.set(k, v);
    return next;
  }
  private readonly factories = new Map<string, FieldFactory>();
  register(kind: string, factory: FieldFactory): void {
    if (!kind || kind.startsWith("builtin/") || this.factories.has(kind))
      throw new RangeError("Invalid field factory name");
    this.factories.set(kind, factory);
  }
  create(kind: string, state: StateValue, dim: 2 | 3): ForceField {
    const f = this.factories.get(kind);
    if (!f) throw new Error("Missing force field factory " + kind);
    return f(copyStateValue(state), dim);
  }
}
type Eval = (s: FieldSample, o: Float64Array) => void;
function compile<V extends readonly number[]>(d: FieldDefinition<V>, dim: 2 | 3): ForceField {
  const value = copyStateValue(d),
    v = (p: readonly number[]): Vector3 => {
      checkVector(p, dim, "field vector");
      return [p[0]!, p[1]!, p[2] ?? 0];
    };
  const add = (out: Float64Array, x: number, y: number, z: number, mul: number) => {
    out[0] = out[0]! + x * mul;
    out[1] = out[1]! + y * mul;
    out[2] = out[2]! + z * mul;
  };
  let evaluate: Eval;
  switch (d.kind) {
    case "uniform-gravity": {
      const a = v(d.acceleration);
      evaluate = (s, o) => add(o, ...a, s.gravityFactor);
      break;
    }
    case "directional": {
      const a = v(d.force);
      evaluate = (s, o) => add(o, ...a, 1 / s.mass);
      break;
    }
    case "point-gravity": {
      const a = v(d.center),
        mu = finite(d.gravitationalParameter, "gravitational parameter"),
        eps = nonnegative(d.softening ?? 0, "gravity softening");
      evaluate = (s, o) => {
        const x = a[0] - s.position[0]!,
          y = a[1] - s.position[1]!,
          z = a[2] - s.position[2]!,
          r2 = x * x + y * y + z * z + eps * eps;
        if (r2) add(o, x, y, z, (s.gravityFactor * mu) / (r2 * Math.sqrt(r2)));
      };
      break;
    }
    case "radial": {
      const a = v(d.center),
        r = positive(d.radius, "radial radius"),
        force = finite(d.force, "radial force");
      evaluate = (s, o) => {
        const x = s.position[0]! - a[0],
          y = s.position[1]! - a[1],
          z = s.position[2]! - a[2],
          len = Math.hypot(x, y, z);
        if (len > 0 && len < r) add(o, x, y, z, (force * (1 - len / r)) / (len * s.mass));
      };
      break;
    }
    case "vortex": {
      const a = v(d.center),
        axis = Vector3.normalize(d.axis ?? (dim === 2 ? [0, 0, 1] : [0, 1, 0])),
        r = positive(d.radius, "vortex radius"),
        strength = finite(d.strength, "vortex strength");
      if (dim === 2 && (axis[0] !== 0 || axis[1] !== 0))
        throw new RangeError("Planar vortex axis must be perpendicular");
      evaluate = (s, o) => {
        const x = s.position[0]! - a[0],
          y = s.position[1]! - a[1],
          z = s.position[2]! - a[2],
          tx = axis[1] * z - axis[2] * y,
          ty = axis[2] * x - axis[0] * z,
          tz = axis[0] * y - axis[1] * x,
          len = Math.hypot(tx, ty, tz);
        if (len && len < r) add(o, tx, ty, tz, (strength * (1 - len / r)) / len);
      };
      break;
    }
    case "wind": {
      const a = v(d.velocity),
        drag = nonnegative(d.coefficient, "wind drag");
      evaluate = (s, o) => {
        const x = a[0] - s.velocity[0]!,
          y = a[1] - s.velocity[1]!,
          z = a[2] - s.velocity[2]!;
        add(o, x, y, z, (drag * Math.hypot(x, y, z)) / s.mass);
      };
      break;
    }
    case "drag": {
      const l = nonnegative(d.linear ?? 0, "linear drag"),
        q = nonnegative(d.quadratic ?? 0, "quadratic drag");
      evaluate = (s, o) => {
        const v = s.velocity;
        add(o, v[0]!, v[1]!, v[2]!, -(l + q * Math.hypot(v[0]!, v[1]!, v[2]!)) / s.mass);
      };
      break;
    }
    case "buoyancy": {
      const n = Vector3.normalize(v(d.normal)),
        acc = v(d.acceleration),
        offset = finite(d.offset, "fluid plane"),
        rho = positive(d.density, "fluid density"),
        volume = positive(d.volume, "displaced volume"),
        depth = positive(d.depth, "immersed depth");
      evaluate = (s, o) => {
        const p = s.position,
          wet = Math.max(
            0,
            Math.min(1, (offset - n[0] * p[0]! - n[1] * p[1]! - n[2] * p[2]!) / depth),
          );
        add(o, ...acc, (-rho * volume * wet) / s.mass);
      };
      break;
    }
    default:
      throw new RangeError("Unknown force field");
  }
  return { accumulate: evaluate, capture: () => copyStateValue(value) };
}
export class ForceFields<V extends readonly number[]> {
  private readonly entries = new Map<string, { kind: string; field: ForceField }>();
  private batch: ForceField[] = [];
  constructor(
    readonly dimension: 2 | 3,
    private readonly beforeChange: () => void = () => {},
    readonly registry = new ForceFieldRegistry(),
  ) {}
  get timeDependent(): boolean {
    for (const e of this.entries.values()) if (!e.kind.startsWith("builtin/")) return true;
    return false;
  }
  get size(): number {
    return this.batch.length;
  }
  set(name: string, definition: FieldDefinition<V>): void {
    this.install(name, "builtin/" + definition.kind, compile(definition, this.dimension));
  }
  setCustom(name: string, kind: string, state: StateValue): void {
    this.install(name, kind, this.registry.create(kind, state, this.dimension));
  }
  private install(name: string, kind: string, field: ForceField) {
    if (!name) throw new RangeError("Field requires a name");
    this.beforeChange();
    this.entries.set(name, { kind, field });
    this.batch = [...this.entries.values()].map((e) => e.field);
  }
  remove(name: string): boolean {
    if (!this.entries.has(name)) return false;
    this.beforeChange();
    this.entries.delete(name);
    this.batch = [...this.entries.values()].map((e) => e.field);
    return true;
  }
  accumulate(s: FieldSample, out: Float64Array): void {
    for (const field of this.batch) field.accumulate(s, out);
  }
  snapshot(): StateValue {
    return [...this.entries].map(([name, e]) => ({ name, kind: e.kind, state: e.field.capture() }));
  }
  restore(input: unknown): void {
    const next = new Map<string, { kind: string; field: ForceField }>();
    for (const raw of stateArray(input)) {
      const e = stateRecord(raw);
      if (typeof e.name !== "string" || !e.name || next.has(e.name) || typeof e.kind !== "string")
        throw new RangeError("Invalid saved force field");
      const data = copyStateValue(e.state);
      let field: ForceField;
      if (e.kind.startsWith("builtin/")) {
        const d = stateRecord(data);
        if (e.kind !== "builtin/" + d.kind) throw new RangeError("Field definition mismatch");
        field = compile(d as unknown as FieldDefinition<V>, this.dimension);
      } else field = this.registry.create(e.kind, data, this.dimension);
      next.set(e.name, { kind: e.kind, field });
    }
    this.beforeChange();
    this.entries.clear();
    for (const [name, field] of next) this.entries.set(name, field);
    this.batch = [...next.values()].map((e) => e.field);
  }
}
