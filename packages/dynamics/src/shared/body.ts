import { hasOwnKey, SparseIndex, positive } from "@ningy/physics-core";
import { numberParameter } from "@ningy/physics-config";
import { Float64Columns } from "@ningy/physics-memory";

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
  /** Planar inertia or isotropic spatial inertia, about the center of mass, in kg m². */
  readonly inertia?: number;
}
export const STATIC = 0,
  KINEMATIC = 1,
  DYNAMIC = 2;
const shared = [
  "motion",
  "invMass",
  "invInertia",
  "gravityFactor",
  "linearDamping",
  "angularDamping",
] as const;
type Common = (typeof shared)[number];

/** Sole owner of rigid-body state. The sparse index follows the same swap as the SoA columns. */
export abstract class BodyStore<Field extends string> {
  readonly index = new SparseIndex();
  readonly data: Float64Columns<Common | Field>;
  protected constructor(fields: readonly Field[], capacity = 16) {
    this.data = new Float64Columns([...shared, ...fields], capacity);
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
    for (const [name, value] of updates) this.data.fields[name][row] = value;
  }
  protected insert(key: number, options: BodyOptions, inertiaScale: number): number {
    const type = options.type ?? "dynamic";
    if (type !== "static" && type !== "kinematic" && type !== "dynamic")
      throw new RangeError("Unknown body type");
    const mass = positive(options.mass ?? 1, "mass"),
      inertia = positive(options.inertia ?? mass * inertiaScale, "inertia");
    const invMass = positive(1 / mass, "inverse mass"),
      invInertia = positive(1 / inertia, "inverse inertia");
    const gravityFactor = bodyParameters.gravityFactor.parse(options.gravityFactor ?? 1);
    const linearDamping = bodyParameters.linearDamping.parse(options.linearDamping ?? 0);
    const angularDamping = bodyParameters.angularDamping.parse(options.angularDamping ?? 0);
    const row = this.index.add(key);
    this.data.append();
    const f = this.data.fields;
    f.motion[row] = type === "dynamic" ? DYNAMIC : type === "kinematic" ? KINEMATIC : STATIC;
    f.invMass[row] = type === "dynamic" ? invMass : 0;
    f.invInertia[row] = type === "dynamic" ? invInertia : 0;
    f.gravityFactor[row] = gravityFactor;
    f.linearDamping[row] = linearDamping;
    f.angularDamping[row] = angularDamping;
    return row;
  }
}
