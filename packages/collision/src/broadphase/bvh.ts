import { positive, integer } from "@ningy/physics-core";
import { StaticBvh } from "@ningy/physics-geometry";
import { boundsAt } from "./proxy-bounds.js";
import { SweepAndPrune, type BroadPhase, type BroadPhaseBounds } from "./strategies.js";
export class BvhBroadPhase implements BroadPhase {
  private tree: StaticBvh | undefined;
  nodes(visit: Parameters<StaticBvh["nodes"]>[0]): void {
    this.tree?.nodes(visit);
  }
  readonly leafCapacity: number;
  private readonly hits: number[] = [];
  private buildCost = 0;
  readonly rebuildThreshold: number;
  constructor(leafCapacity = 4, rebuildThreshold = 2) {
    this.rebuildThreshold = positive(rebuildThreshold, "BVH rebuild threshold");
    if (this.rebuildThreshold < 1) throw new RangeError("BVH threshold below one");
    this.leafCapacity = integer(leafCapacity, 1, 4096, "BVH leaf capacity");
  }
  pairs(f: BroadPhaseBounds, rows: number[], visit: (a: number, b: number) => void): void {
    rows.sort((a, b) => a - b);
    const boxes = rows.map((i) => boundsAt(f, i));
    let rebuilt = this.tree?.size !== rows.length;
    if (!rebuilt) {
      this.tree!.refit(boxes);
      rebuilt = this.tree!.areaCost() > this.buildCost * this.rebuildThreshold;
    }
    if (rebuilt) {
      this.tree = new StaticBvh(boxes, this.leafCapacity);
      this.buildCost = this.tree.areaCost();
    }
    const tree = this.tree!;
    for (let i = 0; i < rows.length; i++) {
      const a = rows[i]!;
      this.hits.length = 0;
      tree.query(boxes[i]!, (j) => {
        if (j > i) this.hits.push(rows[j]!);
      });
      this.hits.sort((a, b) => a - b);
      for (const b of this.hits) visit(a, b);
    }
  }
}
/** Static pairs and the static BVH are rebuilt only after a static shape or its bounds change. */
export class StaticDynamicPartition implements BroadPhase {
  nodes(visit: Parameters<StaticBvh["nodes"]>[0]): void {
    this.tree.nodes(visit);
    this.movingPhase.nodes?.(visit);
  }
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
