/** Borrowed finite proxy bounds. Strategies may reorder rows, and must visit every overlapping unordered pair exactly once. */
export interface BroadPhaseBounds {
  /** Static rows are zero; absent motion metadata means all rows can move. */ readonly motion?: Float64Array;
  readonly x: Float64Array;
  readonly y: Float64Array;
  readonly z: Float64Array;
  readonly extentX: Float64Array;
  readonly extentY: Float64Array;
  readonly extentZ: Float64Array;
}
export interface BroadPhase {
  nodes?(visit: (bounds: import("@ningy/physics-geometry").Aabb, leaf: boolean) => void): void;
  pairs(bounds: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void;
}
export class SweepAndPrune implements BroadPhase {
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    rows.sort((a, b) => f.x[a]! - f.extentX[a]! - (f.x[b]! - f.extentX[b]!) || a - b);
    for (let i = 0; i < rows.length; i++) {
      const a = rows[i]!,
        right = f.x[a]! + f.extentX[a]!;
      for (let j = i + 1; j < rows.length; j++) {
        const b = rows[j]!;
        if (f.x[b]! - f.extentX[b]! > right) break;

        if (
          Math.abs(f.y[b]! - f.y[a]!) <= f.extentY[a]! + f.extentY[b]! &&
          Math.abs(f.z[b]! - f.z[a]!) <= f.extentZ[a]! + f.extentZ[b]!
        )
          visit(a, b);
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
