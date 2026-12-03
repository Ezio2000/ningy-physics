import { Float64Columns } from "@ningy/physics-memory";
import { checkVector, type Vector3 } from "@ningy/physics-math";
export interface Jacobian {
  readonly linearA: Vector3;
  readonly angularA: Vector3;
  readonly linearB: Vector3;
  readonly angularB: Vector3;
}
export interface RowDefinition extends Jacobian {
  readonly scaleA?: number;
  readonly scaleB?: number;
  readonly a: number;
  readonly b: number;
  readonly error: number;
  readonly target: number;
  readonly lower: number;
  readonly upper: number;
  readonly normalizedSoftness?: number;
  readonly softness: number;
  readonly impulse: number;
  readonly joint: number;
  readonly channel: number;
  readonly positional: boolean;
}
const columns = [
  "a",
  "b",
  "joint",
  "channel",
  "error",
  "target",
  "lower",
  "upper",
  "softness",
  "normalizedSoftness",
  "effectiveSoftness",
  "impulse",
  "delta",
  "mass",
  "positional",
  "scaleA",
  "scaleB",
  "lax",
  "lay",
  "laz",
  "aax",
  "aay",
  "aaz",
  "lbx",
  "lby",
  "lbz",
  "abx",
  "aby",
  "abz",
  "max",
  "may",
  "maz",
  "wax",
  "way",
  "waz",
  "mbx",
  "mby",
  "mbz",
  "wbx",
  "wby",
  "wbz",
] as const;
/** Compact scalar constraints. A positive multiplier applies Jᵀ to both endpoints. */
export class ConstraintRows {
  readonly data: Float64Columns<(typeof columns)[number]>;
  constructor(options: number | import("@ningy/physics-memory").ColumnOptions = 16) {
    this.data = new Float64Columns(columns, options);
  }
  get size() {
    return this.data.size;
  }
  clear(): void {
    this.data.clear();
  }
  add(row: RowDefinition): number {
    for (const key of [row.a, row.b, row.joint, row.channel])
      if (!Number.isSafeInteger(key) || key < 0)
        throw new RangeError("Invalid constraint row index");
    if (
      row.a === row.b ||
      !Number.isFinite(row.error) ||
      !Number.isFinite(row.target) ||
      !Number.isFinite(row.impulse) ||
      (row.normalizedSoftness !== undefined &&
        (!Number.isFinite(row.normalizedSoftness) || row.normalizedSoftness < 0)) ||
      !Number.isFinite(row.softness) ||
      row.softness < 0 ||
      !(row.lower <= row.upper) ||
      row.lower === Infinity ||
      row.upper === -Infinity
    )
      throw new RangeError("Invalid scalar constraint");
    for (const v of [row.linearA, row.angularA, row.linearB, row.angularB])
      checkVector(v, 3, "Jacobian");
    return this.append(row);
  }
  /** Append an internally compiled row with validated joint parameters and body indices. */
  append(row: RowDefinition): number {
    const i = this.data.append(),
      s = this.data.fields;
    s.a[i] = row.a;
    s.b[i] = row.b;
    s.joint[i] = row.joint;
    s.channel[i] = row.channel;
    s.error[i] = row.error;
    s.target[i] = row.target;
    s.lower[i] = row.lower;
    s.upper[i] = row.upper;
    s.softness[i] = row.softness;
    s.normalizedSoftness[i] = row.normalizedSoftness ?? 0;
    s.impulse[i] = row.impulse;
    s.positional[i] = Number(row.positional);
    s.scaleA[i] = row.scaleA ?? 1;
    s.scaleB[i] = row.scaleB ?? 1;
    [s.lax[i], s.lay[i], s.laz[i]] = row.linearA;
    [s.aax[i], s.aay[i], s.aaz[i]] = row.angularA;
    [s.lbx[i], s.lby[i], s.lbz[i]] = row.linearB;
    [s.abx[i], s.aby[i], s.abz[i]] = row.angularB;
    return i;
  }
}
export type RowFields = ConstraintRows["data"]["fields"];
