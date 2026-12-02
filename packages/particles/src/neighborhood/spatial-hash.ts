import type { RealArray } from "@ningy/physics-core";
import { integer, positive } from "@ningy/physics-core";
export interface PointPositions {
  readonly x: RealArray;
  readonly y: RealArray;
  readonly z: RealArray;
}
export type PairVisitor = (
  a: number,
  b: number,
  dx: number,
  dy: number,
  dz: number,
  distanceSquared: number,
) => void;
function hash(x: number, y: number, z: number): number {
  return Math.imul(x, 73856093) ^ Math.imul(y, 19349663) ^ Math.imul(z, 83492791);
}
// Beyond this bound neighboring integer offsets can round to the same cell.
// Saturated outer buckets remain conservative because pairs still use exact distances.
const MAX_CELL = Number.MAX_SAFE_INTEGER - 1;
function cell(coordinate: number, radius: number): number {
  return Math.max(-MAX_CELL, Math.min(MAX_CELL, Math.floor(coordinate / radius)));
}

/** One intrusive bucket chain per hash. Exact cell coordinates disambiguate hash collisions. */
export class SpatialHash3D {
  private heads = new Int32Array(0);
  private next = new Int32Array(0);
  private cx = new Float64Array(0);
  private cy = new Float64Array(0);
  private cz = new Float64Array(0);
  private points: PointPositions | undefined;
  private count = 0;
  private radius = 0;
  rebuild(points: PointPositions, count: number, radius: number): void {
    positive(radius, "neighborhood radius");
    integer(count, 0, Math.min(points.x.length, points.y.length, points.z.length), "point count");
    if (count > this.next.length || !this.heads.length) {
      const capacity = 2 ** Math.ceil(Math.log2(Math.max(8, count)));
      this.next = new Int32Array(capacity);
      this.cx = new Float64Array(capacity);
      this.cy = new Float64Array(capacity);
      this.cz = new Float64Array(capacity);
      this.heads = new Int32Array(capacity * 2);
    }
    this.heads.fill(-1);
    this.points = points;
    this.count = count;
    this.radius = radius;
    const mask = this.heads.length - 1;
    for (let i = 0; i < count; i++) {
      const x = cell(points.x[i]!, radius),
        y = cell(points.y[i]!, radius),
        z = cell(points.z[i]!, radius);
      this.cx[i] = x;
      this.cy[i] = y;
      this.cz[i] = z;
      const bucket = hash(x, y, z) & mask;
      this.next[i] = this.heads[bucket]!;
      this.heads[bucket] = i;
    }
  }
  /** Visit rows within the configured radius of an arbitrary point in the last rebuilt positions. */
  near(
    x: number,
    y: number,
    z: number,
    visit: (row: number, distanceSquared: number) => void,
  ): void {
    const p = this.points;
    if (!p) return;
    const rx = cell(x, this.radius),
      ry = cell(y, this.radius),
      rz = cell(z, this.radius),
      mask = this.heads.length - 1,
      lim = this.radius * this.radius;
    for (let k = -1; k <= 1; k++)
      for (let j = -1; j <= 1; j++)
        for (let i = -1; i <= 1; i++) {
          const cx = rx + i,
            cy = ry + j,
            cz = rz + k;
          for (let n = this.heads[hash(cx, cy, cz) & mask]!; n >= 0; n = this.next[n]!) {
            if (this.cx[n] !== cx || this.cy[n] !== cy || this.cz[n] !== cz) continue;
            const dx = p.x[n]! - x,
              dy = p.y[n]! - y,
              dz = p.z[n]! - z,
              d = dx * dx + dy * dy + dz * dz;
            if (d < lim) visit(n, d);
          }
        }
  }
  /** Enumerate each unordered pair once. Positions must stay fixed after rebuild. */
  forEachPair(visit: PairVisitor): void {
    const p = this.points;
    if (!p) return;
    const limit = this.radius ** 2,
      mask = this.heads.length - 1;
    for (let i = 0; i < this.count; i++)
      for (let dz = -1; dz <= 1; dz++)
        for (let dy = -1; dy <= 1; dy++)
          for (let dx = -1; dx <= 1; dx++) {
            const x = this.cx[i]! + dx,
              y = this.cy[i]! + dy,
              z = this.cz[i]! + dz;
            for (let j = this.heads[hash(x, y, z) & mask]!; j !== -1; j = this.next[j]!) {
              if (j <= i || this.cx[j] !== x || this.cy[j] !== y || this.cz[j] !== z) continue;
              const rx = p.x[j]! - p.x[i]!,
                ry = p.y[j]! - p.y[i]!,
                rz = p.z[j]! - p.z[i]!,
                d2 = rx * rx + ry * ry + rz * rz;
              if (d2 <= limit) visit(i, j, rx, ry, rz, d2);
            }
          }
  }
}
