/** Borrowed finite proxy bounds. Strategies may reorder rows, and must visit every overlapping unordered pair exactly once. */
export interface BroadPhaseBounds {
  readonly x: Float64Array;
  readonly y: Float64Array;
  readonly z: Float64Array;
  readonly radius: Float64Array;
}
export interface BroadPhase {
  pairs(bounds: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void;
}
export class SweepAndPrune implements BroadPhase {
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    rows.sort((a, b) => f.x[a]! - f.radius[a]! - (f.x[b]! - f.radius[b]!) || a - b);
    for (let i = 0; i < rows.length; i++) {
      const a = rows[i]!,
        right = f.x[a]! + f.radius[a]!;
      for (let j = i + 1; j < rows.length; j++) {
        const b = rows[j]!;
        if (f.x[b]! - f.radius[b]! > right) break;
        const r = f.radius[a]! + f.radius[b]!;
        if (Math.abs(f.y[b]! - f.y[a]!) <= r && Math.abs(f.z[b]! - f.z[a]!) <= r) visit(a, b);
      }
    }
  }
}
/** Exhaustive candidate strategy for small scenes and differential validation. */
export class AllPairs implements BroadPhase {
  pairs(_bounds: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    for (let i = 0; i < rows.length; i++)
      for (let j = i + 1; j < rows.length; j++) visit(rows[i]!, rows[j]!);
  }
}
