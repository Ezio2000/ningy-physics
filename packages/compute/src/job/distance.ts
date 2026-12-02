import type { RealArray } from "@ningy/physics-core";
import { integer, BitSet } from "@ningy/physics-core";
import type { PositionColumns } from "../backend/positions.js";
export interface PointMotion extends PositionColumns {
  readonly invMass: RealArray;
  readonly sleeping?: RealArray;
}
export const distanceFields = [
  "a",
  "b",
  "length",
  "compliance",
  "lambda",
  "nx",
  "ny",
  "nz",
] as const;
export type DistanceRows = Readonly<Record<(typeof distanceFields)[number], Float64Array>>;
/** One XPBD row. Immovable endpoints are strictly read-only, allowing shared static anchors across workers. */
export function projectDistanceRow(c: DistanceRows, p: PointMotion, i: number, invH: number): void {
  const a = c.a[i]!,
    b = c.b[i]!,
    wa = p.invMass[a]!,
    wb = p.invMass[b]!;
  if ((!wa || p.sleeping?.[a]) && (!wb || p.sleeping?.[b])) return;
  const x = p.x[b]! - p.x[a]!,
    y = p.y[b]! - p.y[a]!,
    z = p.z ? p.z[b]! - p.z[a]! : 0,
    length = Math.hypot(x, y, z);
  if (length > 0) {
    c.nx[i] = x / length;
    c.ny[i] = y / length;
    c.nz[i] = z / length;
  }
  const nx = c.nx[i]!,
    ny = c.ny[i]!,
    nz = c.nz[i]!,
    alpha = c.compliance[i]! * (invH * invH),
    dl = -(length - c.length[i]! + alpha * c.lambda[i]!) / (wa + wb + alpha);
  c.lambda[i] = c.lambda[i]! + dl;
  if (wa) {
    const da = wa * dl;
    p.x[a] = p.x[a]! - da * nx;
    p.y[a] = p.y[a]! - da * ny;
    p.vx[a] = p.vx[a]! - da * nx * invH;
    p.vy[a] = p.vy[a]! - da * ny * invH;
    if (p.z && p.vz) {
      p.z[a] = p.z[a]! - da * nz;
      p.vz[a] = p.vz[a]! - da * nz * invH;
    }
  }
  if (wb) {
    const db = wb * dl;
    p.x[b] = p.x[b]! + db * nx;
    p.y[b] = p.y[b]! + db * ny;
    p.vx[b] = p.vx[b]! + db * nx * invH;
    p.vy[b] = p.vy[b]! + db * ny * invH;
    if (p.z && p.vz) {
      p.z[b] = p.z[b]! + db * nz;
      p.vz[b] = p.vz[b]! + db * nz * invH;
    }
  }
}
export type ConstraintSchedule = "islands" | "colors";
export interface RowPartition {
  readonly order: Uint32Array;
  readonly offsets: Uint32Array;
}
/** Island order preserves the original relative row order. Rows in a color share no writable endpoint. */
export function partitionConstraints(
  c: Pick<DistanceRows, "a" | "b">,
  rows: number,
  points: number,
  m: RealArray,
  schedule: ConstraintSchedule,
): RowPartition {
  integer(rows, 0, Math.min(c.a.length, c.b.length), "constraint count");
  integer(points, 0, m.length, "point count");
  if (schedule !== "islands" && schedule !== "colors")
    throw new RangeError("Unknown constraint schedule");
  const groups: number[][] = [],
    parent = Int32Array.from({ length: points }, (_, i) => i),
    colors = new Map<number, BitSet>();
  function root(i: number): number {
    while (parent[i] !== i) {
      parent[i] = parent[parent[i]!]!;
      i = parent[i]!;
    }
    return i;
  }
  for (let i = 0; i < rows; i++) {
    const a = integer(c.a[i]!, 0, points - 1, "endpoint A"),
      b = integer(c.b[i]!, 0, points - 1, "endpoint B");
    if (a === b) throw new RangeError("Constraint endpoints coincide");
    if (!m[a] && !m[b]) continue;
    if (schedule === "islands") {
      if (m[a] && m[b]) {
        const x = root(a),
          y = root(b);
        parent[Math.max(x, y)] = Math.min(x, y);
      }
      continue;
    }
    let ua = colors.get(a),
      ub = colors.get(b);
    if (m[a] && !ua) {
      ua = new BitSet();
      colors.set(a, ua);
    }
    if (m[b] && !ub) {
      ub = new BitSet();
      colors.set(b, ub);
    }
    let color = 0;
    while (ua?.has(color) || ub?.has(color)) color++;
    ua?.add(color);
    ub?.add(color);
    (groups[color] ??= []).push(i);
  }
  if (schedule === "islands") {
    const islands = new Map<number, number[]>();
    for (let i = 0; i < rows; i++) {
      const a = c.a[i]!,
        b = c.b[i]!;
      if (!m[a] && !m[b]) continue;
      const r = root(m[a] ? a : b);
      let group = islands.get(r);
      if (!group) {
        group = [];
        islands.set(r, group);
        groups.push(group);
      }
      group.push(i);
    }
  }
  const offsets = new Uint32Array(groups.length + 1);
  for (let i = 0; i < groups.length; i++) offsets[i + 1] = offsets[i]! + groups[i]!.length;
  const order = new Uint32Array(offsets[groups.length]!);
  groups.forEach((g, i) => order.set(g, offsets[i]!));
  return { order, offsets };
}
