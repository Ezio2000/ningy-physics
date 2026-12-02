import { NormalBlock } from "./normal-block.js";
import {
  integer,
  stateRecord,
  stateArray,
  copyStateValue,
  type SparseIndex,
  type StateValue,
} from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";
import type { ContactGeometry } from "@ningy/physics-collision";
import {
  refreshContactArms,
  saveLocalAnchors,
  witnessSeparation,
  type ContactPose,
} from "./anchors.js";
const columns = [
  "keyA",
  "keyB",
  "a",
  "b",
  "feature",
  "stamp",
  "nx",
  "ny",
  "nz",
  "depth",
  "rax",
  "ray",
  "raz",
  "rbx",
  "rby",
  "rbz",
  "lax",
  "lay",
  "laz",
  "lbx",
  "lby",
  "lbz",
  "friction",
  "restitution",
  "sensor",
  "normalMass",
  "tangentMass",
  "tangentCross",
  "bitangentMass",
  "ux",
  "uy",
  "uz",
  "targetVelocity",
  "targetSeparation",
  "normalImpulse",
  "tx",
  "ty",
  "tz",
  "subshapeA",
  "subshapeB",
] as const;
export type ContactFields = Readonly<Record<(typeof columns)[number], Float64Array>>;

/** Persistent manifold rows keyed by entity pair and geometric feature, independent of dense body order. */
export class ContactBatch {
  readonly data = new Float64Columns(columns);
  private readonly pairs = new Map<number, Map<number, number[]>>();
  private readonly memberships: number[][] = [];
  private readonly blocks = new WeakMap<readonly number[], NormalBlock>();
  blockAt(row: number): NormalBlock | undefined {
    const rows = this.memberships[row]!;
    if (rows.length < 2 || rows.length > 4) return undefined;
    let block = this.blocks.get(rows);
    if (!block) {
      block = new NormalBlock(rows);
      this.blocks.set(rows, block);
    }
    return block;
  }
  private frame = 0;
  get size(): number {
    return this.data.size;
  }
  captureState(): StateValue {
    const groups: StateValue[] = [];
    for (const [a, partners] of this.pairs)
      for (const [b, rows] of partners) groups.push([a, b, [...rows]]);
    return { frame: this.frame, columns: this.data.captureState(), groups };
  }
  loadState(input: StateValue, validate: (key: number) => void): void {
    if (this.size) throw new Error("Expected an empty contact cache");
    const s = stateRecord(input);
    if (typeof s.frame !== "number") throw new TypeError("Invalid contact epoch");
    this.frame = integer(s.frame, 0, Number.MAX_SAFE_INTEGER, "contact epoch");
    this.data.loadState(copyStateValue(s.columns));
    const f = this.data.fields,
      seen = new Set<number>();
    for (const entry of stateArray(s.groups)) {
      const group = stateArray(entry);
      if (
        group.length !== 3 ||
        typeof group[0] !== "number" ||
        typeof group[1] !== "number" ||
        group[0] === group[1]
      )
        throw new TypeError("Invalid contact group");
      const a = group[0],
        b = group[1];
      validate(a);
      validate(b);
      let partners = this.pairs.get(a);
      if (!partners) {
        partners = new Map();
        this.pairs.set(a, partners);
      }
      if (partners.has(b)) throw new RangeError("Duplicate contact group");
      const rows: number[] = [],
        features = new Set<string>();
      partners.set(b, rows);
      for (const member of stateArray(group[2])) {
        if (typeof member !== "number") throw new TypeError("Invalid contact row");
        const i = integer(member, 0, this.size - 1, "contact row");
        if (
          seen.has(i) ||
          features.has(f.subshapeA[i] + "/" + f.subshapeB[i] + "/" + f.feature[i]) ||
          f.keyA[i] !== a ||
          f.keyB[i] !== b ||
          f.stamp[i] !== this.frame ||
          Math.abs(Math.hypot(f.nx[i]!, f.ny[i]!, f.nz[i]!) - 1) > 1e-9 ||
          f.normalImpulse[i]! < 0
        )
          throw new RangeError("Inconsistent contact state");
        seen.add(i);
        integer(f.subshapeA[i]!, 0, Number.MAX_SAFE_INTEGER, "subshape A");
        integer(f.subshapeB[i]!, 0, Number.MAX_SAFE_INTEGER, "subshape B");
        features.add(f.subshapeA[i] + "/" + f.subshapeB[i] + "/" + f.feature[i]);
        rows.push(i);
        this.memberships[i] = rows;
      }
      if (!rows.length) throw new RangeError("Empty saved contact group");
    }
    if (seen.size !== this.size) throw new RangeError("Incomplete saved contact cache");
  }
  /** During temporal substeps rotate the original anchors and discard contacts that have separated. */
  refresh(p: ContactPose, breakingDistance: number): void {
    const c = this.data.fields;
    for (let i = this.size - 1; i >= 0; i--) {
      const a = c.a[i]!,
        b = c.b[i]!;
      refreshContactArms(c, i, p, a, b);
      const gap = witnessSeparation(c, i, p, a, b) - c.targetSeparation[i]!;
      if (gap > breakingDistance) this.remove(i);
      else c.depth[i] = Math.max(0, -gap);
    }
  }
  invalidate(): void {
    this.data.clear();
    this.pairs.clear();
    this.memberships.length = 0;
  }
  begin(): void {
    this.frame++;
  }
  touch(c: Readonly<ContactGeometry>, bodies: SparseIndex, p: ContactPose): void {
    let partners = this.pairs.get(c.a);
    if (!partners) {
      partners = new Map();
      this.pairs.set(c.a, partners);
    }
    let points = partners.get(c.b);
    if (!points) {
      points = [];
      partners.set(c.b, points);
    }
    const fields = this.data.fields;
    let i = -1;
    for (const row of points)
      if (
        fields.feature[row] === c.feature &&
        fields.subshapeA[row] === c.subshapeA &&
        fields.subshapeB[row] === c.subshapeB
      ) {
        i = row;
        break;
      }
    if (i < 0) {
      i = this.data.append();
      points.push(i);
      this.memberships[i] = points;
    }
    const f = this.data.fields,
      a = bodies.rowOf(c.a),
      b = bodies.rowOf(c.b);
    if (f.nx[i]! * c.nx + f.ny[i]! * c.ny + f.nz[i]! * c.nz < 0.95) {
      f.normalImpulse[i] = 0;
      f.tx[i] = 0;
      f.ty[i] = 0;
      f.tz[i] = 0;
    }
    f.keyA[i] = c.a;
    f.keyB[i] = c.b;
    f.a[i] = a;
    f.b[i] = b;
    f.feature[i] = c.feature;
    f.subshapeA[i] = c.subshapeA;
    f.subshapeB[i] = c.subshapeB;
    f.stamp[i] = this.frame;
    f.nx[i] = c.nx;
    f.ny[i] = c.ny;
    f.nz[i] = c.nz;
    f.depth[i] = c.depth;
    f.rax[i] = c.rax;
    f.ray[i] = c.ray;
    f.raz[i] = c.raz;
    f.rbx[i] = c.rbx;
    f.rby[i] = c.rby;
    f.rbz[i] = c.rbz;
    f.friction[i] = c.friction;
    f.restitution[i] = c.restitution;
    f.sensor[i] = Number(c.sensor);
    saveLocalAnchors(f, i, p, a, b);
    f.targetSeparation[i] = c.restGap ?? witnessSeparation(f, i, p, a, b) + c.depth;
  }
  end(): void {
    const stamps = this.data.fields.stamp;
    for (let i = this.size - 1; i >= 0; i--) if (stamps[i] !== this.frame) this.remove(i);
  }
  forget(key: number): void {
    const f = this.data.fields;
    for (let i = this.size - 1; i >= 0; i--)
      if (f.keyA[i] === key || f.keyB[i] === key) this.remove(i);
  }
  private remove(i: number): void {
    const f = this.data.fields,
      a = f.keyA[i]!,
      b = f.keyB[i]!,
      partners = this.pairs.get(a)!,
      points = partners.get(b)!;
    points.splice(points.indexOf(i), 1);
    if (!points.length) partners.delete(b);
    if (!partners.size) this.pairs.delete(a);
    const last = this.size - 1;
    this.memberships[i] = this.memberships[last]!;
    this.memberships.pop();
    this.data.remove(i);
    if (i < last) {
      const moved = this.pairs.get(f.keyA[i]!)!.get(f.keyB[i]!)!;
      moved[moved.indexOf(last)] = i;
    }
  }
}
