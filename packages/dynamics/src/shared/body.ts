import { withNumericGuides } from "@ningy/physics-config";
import {
  hasOwnKey,
  SparseIndex,
  positive,
  stateRecord,
  copyStateValue,
  stateArray,
  type StateValue,
} from "@ningy/physics-core";
import { numberParameter } from "@ningy/physics-config";
import { RealColumns, type RealColumnOptions } from "@ningy/physics-memory";

import { motionLimitParameters, motionLimitFields } from "./motion-limits.js";
export const bodyParameters = withNumericGuides(
  {
    ...motionLimitParameters,
    gravityFactor: numberParameter(1, -Number.MAX_VALUE, Number.MAX_VALUE, {
      description: "Gravity multiplier",
      unit: "1",
    }),
    linearDamping: numberParameter(0, 0, Number.MAX_VALUE, {
      description: "Linear damping",
      unit: "1/s",
    }),
    angularDamping: numberParameter(0, 0, Number.MAX_VALUE, {
      description: "Angular damping",
      unit: "1/s",
    }),
  },
  {
    linearLock: [[0, 7], [0, 7], 1],
    angularLock: [[0, 7], [0, 7], 1],
    linearDamping: [[0, 2], [0, 10], 0.01],
    angularDamping: [[0, 2], [0, 10], 0.01],
    gravityFactor: [[0, 2], [-2, 4], 0.01],
    maxLinearSpeed: [[1, 100], [0, 200], 0.1],
    maxAngularSpeed: [[1, 40], [0, 100], 0.1],
    linearSleepThreshold: [[0.01, 0.08], [0, 0.25], 0.001],
    angularSleepThreshold: [[0.01, 0.1], [0, 0.5], 0.001],
    sleepDelay: [[0.2, 1], [0, 4], 0.01],
    solverIterationOverride: [[4, 20], [0, 48], 1],
  },
);
export type BodyParameters = Partial<Record<keyof typeof bodyParameters, number>>;
export type BodyType = "static" | "kinematic" | "dynamic";
export interface BodyOptions extends BodyParameters {
  readonly type?: BodyType;
  readonly mass?: number;
}
export const STATIC = 0,
  KINEMATIC = 1,
  DYNAMIC = 2;
const shared = [
  "sleeping",
  "quietTime",
  "motion",
  "invMass",
  "gravityFactor",
  "linearDamping",
  "angularDamping",
] as const;
type Common = (typeof shared)[number] | keyof typeof motionLimitParameters;

/** Sole owner of rigid-body state. The sparse index follows the same swap as the SoA columns. */
export abstract class BodyStore<Field extends string> {
  readonly index = new SparseIndex();
  readonly data: RealColumns<Common | Field>;
  private readonly limited = new Set<number>();
  private readonly constrained = new Set<number>();
  get hasConstrainedRows(): boolean {
    return this.constrained.size > 0;
  }
  get hasVelocityLimits(): boolean {
    return this.limited.size > 0;
  }
  protected abstract enforceRow(row: number): void;
  enforceMotion(): void {
    for (const key of this.limited) this.enforceRow(this.index.rowOf(key));
  }
  protected enforceIfLimited(i: number): void {
    if (this.limited.size) this.enforceRow(i);
  }
  private track(i: number): void {
    const key = this.index.keyAt(i),
      f = this.data.fields;
    if (
      f.linearLock[i] ||
      f.angularLock[i] ||
      f.maxLinearSpeed[i]! >= 0 ||
      f.maxAngularSpeed[i]! >= 0
    )
      this.limited.add(key);
    else this.limited.delete(key);
    if (f.linearLock[i] || f.angularLock[i] || f.solverIterationOverride[i])
      this.constrained.add(key);
    else this.constrained.delete(key);
  }
  protected constructor(fields: readonly Field[], capacity: number | RealColumnOptions = 16) {
    this.data = new RealColumns([...shared, ...fields, ...motionLimitFields], capacity, [
      "x",
      "y",
      "z",
      "angle",
      "qx",
      "qy",
      "qz",
      "qw",
      "invMass",
      "invInertia",
      ...fields.filter((k) => k.startsWith("inertia") || k.startsWith("inverse")),
    ]);
  }
  captureState(): StateValue {
    return {
      keys: this.index.keys(),
      columns: this.data.captureState(),
      precision: this.data.precision,
    };
  }
  loadState(input: StateValue, validate?: (key: number) => void): void {
    if (this.size) throw new Error("Expected an empty body store");
    const s = stateRecord(input);
    const columns = stateRecord(s.columns),
      names = stateArray(columns.fields);
    if (
      !names.includes("linearLock") &&
      typeof columns.rows === "number" &&
      Number.isSafeInteger(columns.rows) &&
      columns.rows >= 0 &&
      columns.bytes instanceof Uint8Array &&
      columns.bytes.length === columns.rows * names.length * 8
    ) {
      const n = columns.rows,
        bytes = new Uint8Array(columns.bytes.length + n * motionLimitFields.length * 8),
        view = new DataView(bytes.buffer);
      bytes.set(columns.bytes);
      let offset = columns.bytes.length;
      for (const k of motionLimitFields)
        for (let i = 0; i < n; i++, offset += 8)
          view.setFloat64(offset, motionLimitParameters[k].defaultValue, true);
      this.data.loadState(
        copyStateValue({ ...columns, fields: [...names, ...motionLimitFields], bytes }),
      );
    } else this.data.loadState(copyStateValue(columns));
    this.index.restoreKeys(s.keys, this.size, validate);
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      const motion = f.motion[i]!,
        sleep = f.sleeping[i]!;
      if (
        ![STATIC, KINEMATIC, DYNAMIC].includes(motion) ||
        (motion === DYNAMIC ? !(f.invMass[i]! > 0) : f.invMass[i] !== 0) ||
        (sleep !== 0 && sleep !== 1) ||
        f.linearDamping[i]! < 0 ||
        f.angularDamping[i]! < 0 ||
        f.quietTime[i]! < 0
      )
        throw new RangeError("Invalid rigid-body state");
      for (const k of motionLimitFields) motionLimitParameters[k].parse(f[k][i]);
      this.track(i);
    }
  }
  get size(): number {
    return this.data.size;
  }
  remove(key: number): void {
    this.limited.delete(key);
    this.constrained.delete(key);
    const row = this.index.remove(key);
    if (row >= 0) this.data.remove(row);
  }
  row(key: number): number {
    const row = this.index.rowOf(key);
    if (row < 0) throw new RangeError("Missing rigid body");
    return row;
  }
  parametersAt(row: number) {
    return Object.fromEntries(
      (Object.keys(bodyParameters) as (keyof BodyParameters)[]).map((k) => [
        k,
        this.data.fields[k][row]!,
      ]),
    ) as Record<keyof BodyParameters, number>;
  }
  validateParameters(patch: BodyParameters): void {
    for (const [k, v] of Object.entries(patch)) {
      if (!hasOwnKey(bodyParameters, k)) throw new Error("Unknown body parameter " + k);
      const name = k as keyof typeof bodyParameters;
      this.data.assertRepresentable(name, bodyParameters[name].parse(v));
    }
  }
  configure(row: number, patch: BodyParameters): void {
    const updates = Object.entries(patch).map(([key, value]) => {
      if (!hasOwnKey(bodyParameters, key)) throw new Error("Unknown body parameter " + key);
      const name = key as keyof typeof bodyParameters;
      return [name, bodyParameters[name].parse(value)] as const;
    });
    if (this.data.precision !== "float64")
      for (const [name, value] of updates) this.data.assertRepresentable(name, value);
    for (const [name, value] of updates) this.data.fields[name][row] = value;
    this.track(row);
    this.enforceIfLimited(row);
  }
  protected insert(key: number, options: BodyOptions): number {
    const type = options.type ?? "dynamic";
    if (type !== "static" && type !== "kinematic" && type !== "dynamic")
      throw new RangeError("Unknown body type");
    const mass = positive(options.mass ?? 1, "mass");
    const invMass = positive(1 / mass, "inverse mass");
    const gravityFactor = bodyParameters.gravityFactor.parse(options.gravityFactor ?? 1);
    const linearDamping = bodyParameters.linearDamping.parse(options.linearDamping ?? 0);
    const angularDamping = bodyParameters.angularDamping.parse(options.angularDamping ?? 0);
    if (this.data.precision !== "float64") {
      this.data.assertRepresentable("invMass", invMass, true);
      this.data.assertRepresentable("gravityFactor", gravityFactor);
      this.data.assertRepresentable("linearDamping", linearDamping);
      this.data.assertRepresentable("angularDamping", angularDamping);
    }
    for (const name of motionLimitFields)
      if (options[name] !== undefined) motionLimitParameters[name].parse(options[name]);
    this.data.ensureAdditional();
    const row = this.index.add(key);
    this.data.append();
    const f = this.data.fields;
    f.motion[row] = type === "dynamic" ? DYNAMIC : type === "kinematic" ? KINEMATIC : STATIC;
    f.invMass[row] = type === "dynamic" ? invMass : 0;
    f.gravityFactor[row] = gravityFactor;
    f.linearDamping[row] = linearDamping;
    f.angularDamping[row] = angularDamping;
    for (const k of motionLimitFields)
      f[k][row] = options[k] ?? motionLimitParameters[k].defaultValue;
    this.track(row);
    return row;
  }
}
