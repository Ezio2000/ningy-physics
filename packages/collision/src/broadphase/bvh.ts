import { integer } from "@ningy/physics-core";
import { StaticBvh } from "@ningy/physics-geometry";
import { boundsAt } from "./proxy-bounds.js";
import { SweepAndPrune, type BroadPhase, type BroadPhaseBounds } from "./strategies.js";
export class BvhBroadPhase implements BroadPhase {
  private tree: StaticBvh | undefined;
  readonly leafCapacity: number;
  private readonly hits: number[] = [];
  constructor(leafCapacity = 4) {
    this.leafCapacity = integer(leafCapacity, 1, 4096, "BVH leaf capacity");
  }
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    rows.sort((a, b) => a - b);
    const boxes = rows.map((i) => boundsAt(f, i));
    if (this.tree?.size === rows.length) this.tree.refit(boxes);
    else this.tree = new StaticBvh(boxes, this.leafCapacity);
    for (let i = 0; i < rows.length; i++) {
      const a = rows[i]!;
      this.hits.length = 0;
      this.tree.query(boxes[i]!, (j) => {
        if (j > i) this.hits.push(rows[j]!);
      });
      this.hits.sort((a, b) => a - b);
      for (const b of this.hits) visit(a, b);
    }
  }
}
/** Static pairs and the static BVH are rebuilt only after a static shape or its bounds change. */
export class StaticDynamicPartition implements BroadPhase {
  private staticRows: number[] = [];
  private staticBounds: ReturnType<typeof boundsAt>[] = [];
  private staticPairs: number[] = [];
  private tree = new StaticBvh([]);
  private readonly moving: number[] = [];
  rebuilds = 0;
  constructor(readonly movingPhase: BroadPhase = new SweepAndPrune()) {}
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    const fixed: number[] = [];
    this.moving.length = 0;
    for (const row of rows) (f.motion?.[row] === 0 ? fixed : this.moving).push(row);
    fixed.sort((a, b) => a - b);
    const bounds = fixed.map((i) => boundsAt(f, i));
    const changed =
      fixed.length !== this.staticRows.length ||
      fixed.some((id, i) => {
        const b = bounds[i]!,
          p = this.staticBounds[i];
        return (
          this.staticRows[i] !== id ||
          !p ||
          b.minX !== p.minX ||
          b.minY !== p.minY ||
          b.minZ !== p.minZ ||
          b.maxX !== p.maxX ||
          b.maxY !== p.maxY ||
          b.maxZ !== p.maxZ
        );
      });
    if (changed) {
      this.staticRows = fixed;
      this.staticBounds = bounds;
      this.tree = new StaticBvh(bounds);
      this.staticPairs = [];
      this.rebuilds++;
      for (let i = 0; i < fixed.length; i++)
        this.tree.query(bounds[i]!, (j) => {
          if (j > i) this.staticPairs.push(fixed[i]!, fixed[j]!);
        });
    }
    for (let i = 0; i < this.staticPairs.length; i += 2)
      visit(this.staticPairs[i]!, this.staticPairs[i + 1]!);
    this.movingPhase.pairs(f, this.moving, visit);
    for (const row of this.moving)
      this.tree.query(boundsAt(f, row), (j) => {
        visit(Math.min(row, fixed[j]!), Math.max(row, fixed[j]!));
      });
  }
}
