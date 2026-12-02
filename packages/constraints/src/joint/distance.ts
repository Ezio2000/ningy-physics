import { HandleTable, SparseIndex, positive, nonnegative, type Handle } from "@ningy/physics-core";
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
  readonly data = new Float64Columns(columns);
  private readonly handles = new HandleTable<Kind>();
  private readonly rows = new SparseIndex();
  get size(): number {
    return this.data.size;
  }
  create(a: number, b: number, restLength: number, options: DistanceParameters = {}): Handle<Kind> {
    if (a === b) throw new RangeError("A distance constraint needs distinct endpoints");
    const length = positive(options.length ?? restLength, "rest length"),
      compliance = nonnegative(options.compliance ?? 0, "compliance"),
      damping = nonnegative(options.damping ?? 0, "damping");
    const breakForce =
      options.breakForce === undefined ? Infinity : positive(options.breakForce, "break force");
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
    return this.handles.has(id);
  }
  endpoints(id: Handle<Kind>): readonly [number, number] {
    const i = this.rows.rowOf(this.handles.require(id)),
      f = this.data.fields;
    return [f.keyA[i]!, f.keyB[i]!];
  }
  reactionForce(id: Handle<Kind>): number {
    return this.data.fields.force[this.rows.rowOf(this.handles.require(id))]!;
  }
  configure(id: Handle<Kind>, options: DistanceParameters): void {
    const i = this.rows.rowOf(this.handles.require(id)),
      f = this.data.fields;
    const updates = Object.entries(options).map(([key, value]) => {
      if (key === "length" || key === "breakForce") return [key, positive(value, key)] as const;
      if (key === "compliance" || key === "damping") return [key, nonnegative(value, key)] as const;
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
