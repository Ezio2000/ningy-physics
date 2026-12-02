import { distanceJointParameters } from "./schema.js";
import {
  HandleTable,
  SparseIndex,
  positive,
  nonnegative,
  stateRecord,
  copyStateValue,
  type StateValue,
  type Handle,
} from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";

export interface DistanceParameters {
  readonly length?: number;
  readonly compliance?: number;
  readonly damping?: number;
  readonly breakForce?: number;
}
const columns = [
  "keyA",
  "keyB",
  "a",
  "b",
  "length",
  "compliance",
  "damping",
  "breakForce",
  "lambda",
  "force",
  "nx",
  "ny",
  "nz",
] as const;
/** Center-to-center distance constraints. Each endpoint is a stable key in the same point store. */
export class DistanceConstraints<Kind extends string = "distance-constraint"> {
  readonly data: Float64Columns<(typeof columns)[number]>;
  constructor(
    private readonly handles = new HandleTable<Kind>(),
    options: number | import("@ningy/physics-memory").ColumnOptions = 16,
  ) {
    this.data = new Float64Columns(columns, options);
  }
  private readonly rows = new SparseIndex();
  get size(): number {
    return this.data.size;
  }
  slotsInUse(): number[] {
    return this.rows.keys();
  }
  at(slot: number): Handle<Kind> | undefined {
    return this.handles.at(slot);
  }
  captureState(): StateValue {
    return {
      handles: copyStateValue(this.handles.snapshot()),
      keys: this.rows.keys(),
      columns: this.data.captureState(),
    };
  }
  loadState(input: StateValue, validate: (key: number) => void): void {
    this.loadRows(input, validate);
    if (this.handles.size !== this.size) throw new RangeError("Constraint count mismatch");
  }
  /** Load distance membership when the world shares one identity table across joint types. */
  loadRows(input: StateValue, validate: (key: number) => void): void {
    if (this.size) throw new Error("Expected an empty constraint store");
    const s = stateRecord(input);
    this.handles.restore(s.handles);
    this.data.loadState(
      copyStateValue(s.columns),
      (name, value) => Number.isFinite(value) || (name === "breakForce" && value === Infinity),
    );

    this.rows.restoreKeys(s.keys, this.size, (key) => {
      if (!this.handles.at(key)) throw new RangeError("Invalid joint slot");
    });
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      validate(f.keyA[i]!);
      validate(f.keyB[i]!);
      if (
        f.keyA[i] === f.keyB[i] ||
        f.length[i]! <= 0 ||
        f.compliance[i]! < 0 ||
        f.damping[i]! < 0 ||
        f.breakForce[i]! <= 0
      )
        throw new RangeError("Invalid distance constraint");
    }
  }
  create(a: number, b: number, restLength: number, options: DistanceParameters = {}): Handle<Kind> {
    if (a === b) throw new RangeError("A distance constraint needs distinct endpoints");
    const length = positive(options.length ?? restLength, "rest length"),
      compliance = nonnegative(options.compliance ?? 0, "compliance"),
      damping = nonnegative(options.damping ?? 0, "damping");
    const breakForce =
      options.breakForce === undefined ? Infinity : positive(options.breakForce, "break force");
    this.data.ensureAdditional();
    const id = this.handles.allocate(),
      i = this.rows.add(id.index);
    this.data.append();
    const f = this.data.fields;
    f.keyA[i] = a;
    f.keyB[i] = b;
    f.length[i] = length;
    f.compliance[i] = compliance;
    f.damping[i] = damping;
    f.breakForce[i] = breakForce;
    f.nx[i] = 1;
    return id;
  }
  has(id: Handle<Kind>): boolean {
    return this.handles.has(id) && this.rows.rowOf(id.index) >= 0;
  }
  endpoints(id: Handle<Kind>): readonly [number, number] {
    const i = this.rows.rowOf(this.handles.require(id)),
      f = this.data.fields;
    return [f.keyA[i]!, f.keyB[i]!];
  }
  sample(id: Handle<Kind>) {
    const i = this.rows.rowOf(this.handles.require(id)),
      f = this.data.fields;
    return {
      normal: [f.nx[i]!, f.ny[i]!, f.nz[i]!] as const,
      signedForce: Math.sign(f.lambda[i]!) * f.force[i]!,
      restLength: f.length[i]!,
    };
  }
  settings(id: Handle<Kind>) {
    const i = this.rows.rowOf(this.handles.require(id)),
      f = this.data.fields;
    return {
      length: f.length[i]!,
      damping: f.damping[i]!,
      compliance: f.compliance[i]!,
      breakForce: f.breakForce[i]!,
    };
  }
  reactionForce(id: Handle<Kind>): number {
    return this.data.fields.force[this.rows.rowOf(this.handles.require(id))]!;
  }
  configure(id: Handle<Kind>, options: DistanceParameters): void {
    const i = this.rows.rowOf(this.handles.require(id)),
      f = this.data.fields;
    const updates = Object.entries(options).map(([key, value]) => {
      if (key === "length" || key === "breakForce" || key === "compliance" || key === "damping")
        return [key, distanceJointParameters[key].parse(value)] as const;
      throw new RangeError("Unknown distance parameter " + key);
    });
    for (const [name, value] of updates) f[name][i] = value;
  }
  destroy(id: Handle<Kind>): void {
    const row = this.rows.remove(this.handles.require(id));
    this.data.remove(row);
    this.handles.release(id);
  }
  eraseRow(i: number): void {
    this.destroy(this.handles.at(this.rows.keyAt(i))!);
  }
  forget(key: number): void {
    const f = this.data.fields;
    for (let i = this.size - 1; i >= 0; i--)
      if (f.keyA[i] === key || f.keyB[i] === key) this.eraseRow(i);
  }
}
