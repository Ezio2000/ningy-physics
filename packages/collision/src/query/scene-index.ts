import { StaticBvh, expandedAabb, type Aabb } from "@ningy/physics-geometry";
import type { Vector3 } from "@ningy/physics-math";
import type { ColliderStore } from "../shared/colliders.js";
import { boundsAt } from "../broadphase/proxy-bounds.js";
export type QueryRegion =
  | {
      readonly kind: "ray";
      readonly origin: Vector3;
      readonly direction: Vector3;
      readonly limit: number;
    }
  | { readonly kind: "bounds"; readonly bounds: Aabb }
  | {
      readonly kind: "nearest";
      readonly center: Vector3;
      readonly radius: number;
      readonly limit: number;
    };
/** Built lazily for scene queries. Refit existing topology until area growth warrants rebuilding. Infinite planes stay separate. */
export class SceneQueryIndex {
  private tree: StaticBvh | undefined;
  private rows: number[] = [];
  private planes: number[] = [];
  private dirty = true;
  private version = -1;
  private cost = 0;
  private leaf = 0;
  rebuilds = 0;
  refits = 0;
  lastCandidates = 0;
  invalidate(): void {
    this.dirty = true;
  }
  private prepare(store: ColliderStore): void {
    if (!this.dirty) return;
    const f = store.data.fields,
      rows: number[] = [],
      planes: number[] = [],
      boxes: Aabb[] = [],
      pad = store.convexQuery.tolerance;
    for (let i = 0; i < store.index.size; i++) {
      if (!f.radius[i]) {
        planes.push(i);
        continue;
      }
      rows.push(i);
      boxes.push(expandedAabb(boundsAt(f, i), pad));
    }
    const settings = store.policy.settings;
    let rebuild =
      !this.tree ||
      this.version !== store.index.version ||
      this.leaf !== settings.bvhLeafCapacity ||
      this.rows.length !== rows.length;
    if (!rebuild) {
      this.tree!.refit(boxes);
      this.refits++;
      rebuild = this.tree!.areaCost() > this.cost * settings.bvhRebuildThreshold;
    }
    if (rebuild) {
      this.tree = new StaticBvh(boxes, settings.bvhLeafCapacity);
      this.cost = this.tree.areaCost();
      this.rebuilds++;
    }
    this.rows = rows;
    this.planes = planes;
    this.version = store.index.version;
    this.leaf = settings.bvhLeafCapacity;
    this.dirty = false;
  }
  visit(
    store: ColliderStore,
    region: QueryRegion,
    accept: (row: number) => boolean,
    best: () => number,
  ): void {
    this.lastCandidates = 0;
    const emit = (row: number) => {
      this.lastCandidates++;
      return accept(row);
    };
    if (store.index.size <= 8) {
      for (let i = 0; i < store.index.size; i++) if (!emit(i)) break;
      return;
    }
    this.prepare(store);
    for (const i of this.planes) if (!emit(i)) return;
    const tree = this.tree!,
      row = (id: number) => emit(this.rows[id]!);
    if (region.kind === "bounds") tree.query(region.bounds, row);
    else if (region.kind === "ray")
      tree.raycast(region.origin, region.direction, Math.min(region.limit, best()), (i, limit) =>
        row(i) ? Math.min(limit, best()) : -1,
      );
    else {
      const squared = () =>
        Math.max(0, region.radius + Math.max(0, Math.min(region.limit, best()))) ** 2;
      tree.nearest(region.center, squared(), (i, limit) =>
        row(i) ? Math.min(limit, squared()) : -1,
      );
    }
  }
}
