import { StrictMath } from "@ningy/physics-core";
import type { Vector2Like } from "@ningy/physics-math";

/**
 * Convex hull of a 2D point set by Andrew's monotone chain, O(n log n).
 *
 * Returns indices into `points` in counter-clockwise order starting from the
 * lowest-x (then lowest-y) point. Points closer than `tolerance` to a hull
 * edge's supporting line are treated as collinear and dropped, so the result
 * has strictly convex corners. Fewer than three non-collinear points yield
 * the extreme points only (length < 3), which callers reject as degenerate.
 */
export function convexHull2(points: readonly Vector2Like[], tolerance = 1e-9): number[] {
  const order = points.map((_, i) => i);
  order.sort((i, j) => {
    const a = points[i]!;
    const b = points[j]!;
    return a.x - b.x || a.y - b.y;
  });
  const hull: number[] = [];
  const buildChain = (indices: readonly number[], floor: number): void => {
    for (const index of indices) {
      while (hull.length >= floor + 2) {
        const o = points[hull[hull.length - 2]!]!;
        const a = points[hull[hull.length - 1]!]!;
        const b = points[index]!;
        const cross = (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
        const edge = StrictMath.hypot(b.x - o.x, b.y - o.y);
        if (cross > tolerance * edge) break;
        hull.pop();
      }
      hull.push(index);
    }
  };
  buildChain(order, 0);
  const lowerLength = hull.length;
  hull.pop();
  buildChain(order.slice().reverse(), lowerLength - 1);
  hull.pop();
  return hull;
}
