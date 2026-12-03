import { integer, positive } from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";
import { overlapsRows } from "./proxy-bounds.js";
import type { BroadPhase, BroadPhaseBounds } from "./strategies.js";
type Domain = readonly [number, number, number, number, number, number];
interface Cells {
  reset(domain: Domain, rows: number): void;
  list(x: number, y: number, z: number): number;
  head(bucket: number): number;
  setHead(bucket: number, entry: number): void;
}
class HashCells implements Cells {
  private heads = new Int32Array(16);
  private readonly cells = new Float64Columns(["x", "y", "z", "next", "head"]);
  reset(_domain: Domain, rows: number): void {
    const n = 2 ** Math.ceil(Math.log2(Math.max(16, rows * 2)));
    if (this.heads.length < n) this.heads = new Int32Array(n);
    this.heads.fill(-1);
    this.cells.clear();
  }
  list(x: number, y: number, z: number): number {
    const hash =
      (Math.imul(x, 73856093) ^ Math.imul(y, 19349663) ^ Math.imul(z, 83492791)) &
      (this.heads.length - 1);
    let f = this.cells.fields;
    for (let i = this.heads[hash]!; i >= 0; i = f.next[i]!)
      if (f.x[i] === x && f.y[i] === y && f.z[i] === z) return i;
    const i = this.cells.append();
    f = this.cells.fields;
    f.x[i] = x;
    f.y[i] = y;
    f.z[i] = z;
    f.head[i] = -1;
    f.next[i] = this.heads[hash]!;
    this.heads[hash] = i;
    return i;
  }
  head(bucket: number): number {
    return this.cells.fields.head[bucket]!;
  }
  setHead(bucket: number, entry: number): void {
    this.cells.fields.head[bucket] = entry;
  }
}
class DenseCells implements Cells {
  private heads = new Int32Array(0);
  private x = 0;
  private y = 0;
  private z = 0;
  private nx = 0;
  private ny = 0;
  reset(d: Domain): void {
    this.x = d[0];
    this.y = d[1];
    this.z = d[2];
    this.nx = d[3] - d[0] + 1;
    this.ny = d[4] - d[1] + 1;
    const size = this.nx * this.ny * (d[5] - d[2] + 1);
    if (this.heads.length < size) this.heads = new Int32Array(size);
    this.heads.fill(-1, 0, size);
  }
  list(x: number, y: number, z: number): number {
    return x - this.x + this.nx * (y - this.y + this.ny * (z - this.z));
  }
  head(i: number): number {
    return this.heads[i]!;
  }
  setHead(i: number, v: number): void {
    this.heads[i] = v;
  }
}
abstract class GridPairs implements BroadPhase {
  readonly cellSize: number;
  readonly maxCellsPerProxy: number;
  private ranges = new Float64Array(0);
  private readonly links: number[] = [];
  private readonly items: number[] = [];
  private readonly oversized: number[] = [];
  private readonly candidates: number[] = [];
  constructor(cellSize: number, maxCellsPerProxy: number) {
    this.cellSize = positive(cellSize, "grid cell size");
    this.maxCellsPerProxy = integer(maxCellsPerProxy, 1, 1e6, "per-proxy grid cell limit");
  }
  protected abstract storage(domain: Domain, rows: number): Cells;
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    rows.sort((a, b) => a - b);
    if (this.ranges.length < 6 * f.x.length) this.ranges = new Float64Array(6 * f.x.length);
    const range = this.ranges,
      h = this.cellSize;
    let px = Infinity,
      py = Infinity,
      pz = Infinity,
      qx = -Infinity,
      qy = -Infinity,
      qz = -Infinity;
    for (const row of rows) {
      const i = 6 * row,
        x = Math.floor((f.x[row]! - f.extentX[row]!) / h),
        y = Math.floor((f.y[row]! - f.extentY[row]!) / h),
        z = Math.floor((f.z[row]! - f.extentZ[row]!) / h),
        X = Math.floor((f.x[row]! + f.extentX[row]!) / h),
        Y = Math.floor((f.y[row]! + f.extentY[row]!) / h),
        Z = Math.floor((f.z[row]! + f.extentZ[row]!) / h);
      if (
        Math.max(Math.abs(x), Math.abs(y), Math.abs(z), Math.abs(X), Math.abs(Y), Math.abs(Z)) >=
          Number.MAX_SAFE_INTEGER ||
        (X - x + 1) * (Y - y + 1) * (Z - z + 1) > this.maxCellsPerProxy
      ) {
        range[i] = Infinity;
        continue;
      }
      range[i] = x;
      range[i + 1] = y;
      range[i + 2] = z;
      range[i + 3] = X;
      range[i + 4] = Y;
      range[i + 5] = Z;
      px = Math.min(px, x);
      py = Math.min(py, y);
      pz = Math.min(pz, z);
      qx = Math.max(qx, X);
      qy = Math.max(qy, Y);
      qz = Math.max(qz, Z);
    }
    const domain: Domain = px === Infinity ? [0, 0, 0, 0, 0, 0] : [px, py, pz, qx, qy, qz],
      cells = this.storage(domain, rows.length);
    cells.reset(domain, rows.length);
    this.links.length = this.items.length = this.oversized.length = 0;
    for (let j = 0; j < rows.length; j++) {
      const row = rows[j]!,
        i = row * 6,
        found = this.candidates;
      found.length = 0;
      if (range[i] === Infinity) {
        for (let t = 0; t < j; t++) {
          const a = rows[t]!;
          if (overlapsRows(f, a, row)) found.push(a);
        }
        this.oversized.push(row);
      } else {
        for (const a of this.oversized) if (overlapsRows(f, a, row)) found.push(a);
        const x0 = range[i]!,
          y0 = range[i + 1]!,
          z0 = range[i + 2]!;
        for (let z = z0; z <= range[i + 5]!; z++)
          for (let y = y0; y <= range[i + 4]!; y++)
            for (let x = x0; x <= range[i + 3]!; x++) {
              const bucket = cells.list(x, y, z),
                head = cells.head(bucket);
              for (let k = head; k >= 0; k = this.links[k]!) {
                const a = this.items[k]!,
                  j = 6 * a;
                // The lowest shared cell owns the pair even when both objects span many cells.
                if (
                  x === Math.max(x0, range[j]!) &&
                  y === Math.max(y0, range[j + 1]!) &&
                  z === Math.max(z0, range[j + 2]!) &&
                  overlapsRows(f, a, row)
                )
                  found.push(a);
              }
              const id = this.items.length;
              this.links.push(head);
              this.items.push(row);
              cells.setHead(bucket, id);
            }
      }
      found.sort((a, b) => a - b);
      for (const a of found) visit(a, row);
    }
  }
}
export class SpatialHash extends GridPairs {
  private readonly hash = new HashCells();
  constructor(cellSize = 1, maxCellsPerProxy = 512) {
    super(cellSize, maxCellsPerProxy);
  }
  protected storage(): Cells {
    return this.hash;
  }
}
/** Direct indexed cells for compact extents; switch to sparse buckets when the dense budget is exceeded. */
export class UniformGrid extends GridPairs {
  readonly maxDenseCells: number;
  private readonly grid = new DenseCells();
  private readonly spill = new HashCells();
  usesSparseStorage = false;
  constructor(cellSize = 1, maxDenseCells = 262144, maxCellsPerProxy = 512) {
    super(cellSize, maxCellsPerProxy);
    this.maxDenseCells = integer(maxDenseCells, 1, 2 ** 26, "dense grid budget");
  }
  protected storage(d: Domain): Cells {
    this.usesSparseStorage =
      (d[3] - d[0] + 1) * (d[4] - d[1] + 1) * (d[5] - d[2] + 1) > this.maxDenseCells;
    return this.usesSparseStorage ? this.spill : this.grid;
  }
}
