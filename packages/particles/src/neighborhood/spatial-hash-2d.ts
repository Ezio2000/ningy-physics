import { integer, positive, type RealArray } from "@ningy/physics-core";
type Points = { readonly x: RealArray; readonly y: RealArray };
const cell = (x: number, h: number) =>
  Math.max(-Number.MAX_SAFE_INTEGER + 1, Math.min(Number.MAX_SAFE_INTEGER - 1, Math.floor(x / h)));
const hash = (x: number, y: number) => Math.imul(x, 73856093) ^ Math.imul(y, 19349663);
/** Nine adjacent planar cells suffice for compact support radius h. Exact cell checks disambiguate hash collisions. */
export class SpatialHash2D {
  private heads = new Int32Array(0);
  private next = new Int32Array(0);
  private cx = new Float64Array(0);
  private cy = new Float64Array(0);
  private p: Points | undefined;
  private h = 1;
  private count = 0;
  rebuild(p: Points, n: number, h: number): void {
    integer(n, 0, Math.min(p.x.length, p.y.length), "particle count");
    positive(h, "neighbor radius");
    let cap = 1;
    while (cap < 2 * n) cap *= 2;
    if (this.heads.length < cap) this.heads = new Int32Array(cap);
    if (this.next.length < n) {
      this.next = new Int32Array(n);
      this.cx = new Float64Array(n);
      this.cy = new Float64Array(n);
    }
    this.heads.fill(-1);
    this.p = p;
    this.count = n;
    this.h = h;
    const mask = this.heads.length - 1;
    for (let i = 0; i < n; i++) {
      const x = cell(p.x[i]!, h),
        y = cell(p.y[i]!, h),
        slot = hash(x, y) & mask;
      this.cx[i] = x;
      this.cy[i] = y;
      this.next[i] = this.heads[slot]!;
      this.heads[slot] = i;
    }
  }
  forEachPair(fn: (a: number, b: number, dx: number, dy: number, d2: number) => void): void {
    const p = this.p;
    if (!p) return;
    const limit = this.h * this.h,
      mask = this.heads.length - 1;
    for (let i = 0; i < this.count; i++)
      for (let y = -1; y <= 1; y++)
        for (let x = -1; x <= 1; x++) {
          const bx = this.cx[i]! + x,
            by = this.cy[i]! + y;
          for (let j = this.heads[hash(bx, by) & mask]!; j >= 0; j = this.next[j]!) {
            if (j <= i || this.cx[j] !== bx || this.cy[j] !== by) continue;
            const dx = p.x[j]! - p.x[i]!,
              dy = p.y[j]! - p.y[i]!,
              d2 = dx * dx + dy * dy;
            if (d2 <= limit) fn(i, j, dx, dy, d2);
          }
        }
  }
}
