import { nonnegative } from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";
import type { Aabb } from "@ningy/physics-geometry";
import { boundsAt, overlapsRows } from "./proxy-bounds.js";
import type { BroadPhase, BroadPhaseBounds } from "./strategies.js";
const fields = [
  "minX",
  "minY",
  "minZ",
  "maxX",
  "maxY",
  "maxZ",
  "parent",
  "left",
  "right",
  "height",
  "row",
] as const;
type Key = (typeof fields)[number];
const axes = [
  ["minX", "maxX"],
  ["minY", "maxY"],
  ["minZ", "maxZ"],
] as const;
function cost(x: number, y: number, z: number): number {
  return x * y + y * z + z * x || x + y + z;
}
/** Incrementally refitted, height-balanced AABB tree. Fat leaves avoid reinsertion for small movements. */
export class DynamicAabbTree implements BroadPhase {
  readonly margin: number;
  private readonly nodesData = new Float64Columns(fields);
  private readonly free: number[] = [];
  private readonly leaves = new Map<number, { node: number; epoch: number }>();
  private epoch = 0;
  private root = -1;
  private readonly traversal: number[] = [];
  private readonly candidates: number[] = [];
  reinserts = 0;
  constructor(margin = 0.05) {
    this.margin = nonnegative(margin, "fat AABB margin");
  }
  nodes(visit: (bounds: Aabb, leaf: boolean) => void): void {
    const f = this.nodesData.fields;
    for (let i = 0; i < this.nodesData.size; i++)
      if (f.height[i]! >= 0)
        visit(
          {
            minX: f.minX[i]!,
            minY: f.minY[i]!,
            minZ: f.minZ[i]!,
            maxX: f.maxX[i]!,
            maxY: f.maxY[i]!,
            maxZ: f.maxZ[i]!,
          },
          f.row[i]! >= 0,
        );
  }
  get height(): number {
    return this.root < 0 ? 0 : this.nodesData.fields.height[this.root]!;
  }
  get size(): number {
    return this.leaves.size;
  }
  private allocate(): number {
    const i = this.free.pop() ?? this.nodesData.append(),
      f = this.nodesData.fields;
    f.parent[i] = f.left[i] = f.right[i] = f.row[i] = -1;
    f.height[i] = 0;
    return i;
  }
  private release(i: number): void {
    this.nodesData.fields.height[i] = -1;
    this.free.push(i);
  }
  private join(i: number, a: number, b: number): void {
    const f = this.nodesData.fields;
    for (const [lo, hi] of axes) {
      f[lo][i] = Math.min(f[lo][a]!, f[lo][b]!);
      f[hi][i] = Math.max(f[hi][a]!, f[hi][b]!);
    }
    f.height[i] = 1 + Math.max(f.height[a]!, f.height[b]!);
  }
  private replace(old: number, replacement: number): void {
    const f = this.nodesData.fields,
      p = f.parent[old]!;
    f.parent[replacement] = p;
    if (p < 0) this.root = replacement;
    else if (f.left[p] === old) f.left[p] = replacement;
    else f.right[p] = replacement;
  }
  private balance(i: number): number {
    const f = this.nodesData.fields,
      l = f.left[i]!,
      r = f.right[i]!;
    if (l < 0 || f.height[i]! < 2) return i;
    const bias = f.height[r]! - f.height[l]!;
    if (Math.abs(bias) <= 1) return i;
    const heavy = bias > 0 ? r : l,
      c = f.left[heavy]!,
      d = f.right[heavy]!,
      high = f.height[c]! >= f.height[d]! ? c : d,
      low = high === c ? d : c;
    this.replace(i, heavy);
    f.parent[i] = heavy;
    f.parent[low] = i;
    f.parent[high] = heavy;
    if (bias > 0) {
      f.left[heavy] = i;
      f.right[heavy] = high;
      f.right[i] = low;
    } else {
      f.right[heavy] = i;
      f.left[heavy] = high;
      f.left[i] = low;
    }
    this.join(i, f.left[i]!, f.right[i]!);
    this.join(heavy, f.left[heavy]!, f.right[heavy]!);
    return heavy;
  }
  private refit(i: number): void {
    const f = this.nodesData.fields;
    while (i >= 0) {
      if (f.left[i]! >= 0) this.join(i, f.left[i]!, f.right[i]!);
      i = this.balance(i);
      i = f.parent[i]!;
    }
  }
  private unionCost(a: number, b: number): number {
    const f = this.nodesData.fields;
    return cost(
      Math.max(f.maxX[a]!, f.maxX[b]!) - Math.min(f.minX[a]!, f.minX[b]!),
      Math.max(f.maxY[a]!, f.maxY[b]!) - Math.min(f.minY[a]!, f.minY[b]!),
      Math.max(f.maxZ[a]!, f.maxZ[b]!) - Math.min(f.minZ[a]!, f.minZ[b]!),
    );
  }
  private insert(leaf: number): void {
    let f = this.nodesData.fields;
    if (this.root < 0) {
      this.root = leaf;
      f.parent[leaf] = -1;
      return;
    }
    let near = this.root;
    while (f.left[near]! >= 0) {
      const l = f.left[near]!,
        r = f.right[near]!;
      const dl = this.unionCost(l, leaf) - this.unionCost(l, l),
        dr = this.unionCost(r, leaf) - this.unionCost(r, r);
      near = dl < dr || (dl === dr && f.height[l]! < f.height[r]!) ? l : r;
    }
    const parent = this.allocate();
    f = this.nodesData.fields;
    this.replace(near, parent);
    f.left[parent] = near;
    f.right[parent] = leaf;
    f.parent[near] = parent;
    f.parent[leaf] = parent;
    this.refit(parent);
  }
  private detach(leaf: number): void {
    const f = this.nodesData.fields,
      p = f.parent[leaf]!;
    if (p < 0) {
      this.root = -1;
      return;
    }
    const sibling = f.left[p] === leaf ? f.right[p]! : f.left[p]!,
      grand = f.parent[p]!;
    this.replace(p, sibling);
    this.release(p);
    f.parent[leaf] = -1;
    this.refit(grand);
  }
  private contains(node: number, b: Aabb): boolean {
    const f = this.nodesData.fields;
    return (
      b.minX >= f.minX[node]! &&
      b.maxX <= f.maxX[node]! &&
      b.minY >= f.minY[node]! &&
      b.maxY <= f.maxY[node]! &&
      b.minZ >= f.minZ[node]! &&
      b.maxZ <= f.maxZ[node]!
    );
  }
  private put(node: number, b: Aabb): void {
    const f = this.nodesData.fields,
      m = this.margin;
    for (const [lo, hi] of axes) {
      f[lo][node] = b[lo] - m;
      f[hi][node] = b[hi] + m;
    }
  }
  private sync(f: BroadPhaseBounds, rows: number[]): void {
    const epoch = ++this.epoch;
    this.reinserts = 0;
    for (const row of rows) {
      const b = boundsAt(f, row),
        entry = this.leaves.get(row);
      if (entry) {
        entry.epoch = epoch;
        if (this.contains(entry.node, b)) continue;
        this.detach(entry.node);
        this.put(entry.node, b);
        this.insert(entry.node);
        this.reinserts++;
      } else {
        const i = this.allocate();
        this.nodesData.fields.row[i] = row;
        this.put(i, b);
        this.insert(i);
        this.leaves.set(row, { node: i, epoch });
      }
    }
    for (const [row, e] of this.leaves)
      if (e.epoch !== epoch) {
        this.detach(e.node);
        this.release(e.node);
        this.leaves.delete(row);
      }
  }
  query(b: Aabb, visit: (row: number) => void): void {
    this.traverse(b, visit, []);
  }
  private traverse(b: Aabb, visit: (row: number) => void, stack: number[]): void {
    if (this.root < 0) return;
    const f = this.nodesData.fields;
    stack.length = 0;
    stack.push(this.root);
    while (stack.length) {
      const i = stack.pop()!;
      if (
        b.maxX < f.minX[i]! ||
        b.minX > f.maxX[i]! ||
        b.maxY < f.minY[i]! ||
        b.minY > f.maxY[i]! ||
        b.maxZ < f.minZ[i]! ||
        b.minZ > f.maxZ[i]!
      )
        continue;
      if (f.left[i]! < 0) visit(f.row[i]!);
      else stack.push(f.left[i]!, f.right[i]!);
    }
  }
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    rows.sort((a, b) => a - b);
    this.sync(f, rows);
    const found = this.candidates;
    for (const a of rows) {
      found.length = 0;
      this.traverse(
        boundsAt(f, a),
        (b) => {
          if (b > a && overlapsRows(f, a, b)) found.push(b);
        },
        this.traversal,
      );
      // Leaf history must not affect sequential-impulse ordering or restored state.
      found.sort((a, b) => a - b);
      for (const b of found) visit(a, b);
    }
  }
  debugNodes(visit: (box: Aabb, height: number, row: number) => void): void {
    const f = this.nodesData.fields;
    for (let i = 0; i < this.nodesData.size; i++)
      if (f.height[i]! >= 0) {
        const get = (k: Key) => f[k][i]!;
        visit(
          {
            minX: get("minX"),
            minY: get("minY"),
            minZ: get("minZ"),
            maxX: get("maxX"),
            maxY: get("maxY"),
            maxZ: get("maxZ"),
          },
          f.height[i]!,
          f.row[i]!,
        );
      }
  }
}
