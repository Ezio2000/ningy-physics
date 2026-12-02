import {
  hasOwnKey,
  SparseIndex,
  positive,
  stateRecord,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import { numberParameter } from "@ningy/physics-config";
import { RealColumns, type RealColumnOptions } from "@ningy/physics-memory";

export const bodyParameters = {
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
};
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
type Common = (typeof shared)[number];

/** Sole owner of rigid-body state. The sparse index follows the same swap as the SoA columns. */
export abstract class BodyStore<Field extends string> {
  readonly index = new SparseIndex();
  readonly data: RealColumns<Common | Field>;
  protected constructor(fields: readonly Field[], capacity: number | RealColumnOptions = 16) {
    this.data = new RealColumns([...shared, ...fields], capacity, [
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
    this.data.loadState(copyStateValue(s.columns));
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
    }
  }
  get size(): number {
    return this.data.size;
  }
  remove(key: number): void {
    const row = this.index.remove(key);
    if (row >= 0) this.data.remove(row);
  }
  row(key: number): number {
    const row = this.index.rowOf(key);
    if (row < 0) throw new RangeError("Missing rigid body");
    return row;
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
    this.data.ensureAdditional();
    const row = this.index.add(key);
    this.data.append();
    const f = this.data.fields;
    f.motion[row] = type === "dynamic" ? DYNAMIC : type === "kinematic" ? KINEMATIC : STATIC;
    f.invMass[row] = type === "dynamic" ? invMass : 0;
    f.gravityFactor[row] = gravityFactor;
    f.linearDamping[row] = linearDamping;
    f.angularDamping[row] = angularDamping;
    return row;
  }
}
