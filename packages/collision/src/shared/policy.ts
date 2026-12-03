import { Configuration } from "@ningy/physics-config";
import { Float64Columns } from "@ningy/physics-memory";
import { ConvexQuery } from "../narrowphase/gjk.js";
import { createBroadPhase, describeBroadPhase } from "../broadphase/registry.js";
import type { BroadPhase, BroadPhaseBounds } from "../broadphase/strategies.js";
import { collisionParameters, type CollisionSettings } from "./configuration.js";
const defaults = new Configuration(collisionParameters).resolve();
/** Prepared settings and caches shared by detection, world queries and continuous advancement. */
export class CollisionPolicy {
  settings: CollisionSettings = defaults;
  query = new ConvexQuery();
  active: BroadPhase;
  private readonly padded = new Float64Columns(["extentX", "extentY", "extentZ"]);
  constructor(private readonly initial: BroadPhase) {
    this.active = initial;
  }
  configure(s: CollisionSettings): void {
    const p = this.settings;
    if (s === p) return;
    if (
      s.broadPhaseStrategy !== p.broadPhaseStrategy ||
      s.fatAabbMargin !== p.fatAabbMargin ||
      s.bvhLeafCapacity !== p.bvhLeafCapacity ||
      s.bvhRebuildThreshold !== p.bvhRebuildThreshold ||
      s.gridCellSize !== p.gridCellSize ||
      s.spatialHashCellSize !== p.spatialHashCellSize
    ) {
      const kind = s.broadPhaseStrategy;
      if (kind === "world-default") this.active = this.initial;
      else {
        const opts =
          kind === "dynamic-aabb-tree"
            ? { margin: s.fatAabbMargin }
            : kind === "bvh"
              ? { leafCapacity: s.bvhLeafCapacity, rebuildThreshold: s.bvhRebuildThreshold }
              : kind === "spatial-hash" || kind === "uniform-grid"
                ? { cellSize: kind === "uniform-grid" ? s.gridCellSize : s.spatialHashCellSize }
                : null;
        this.active = createBroadPhase(kind, opts);
      }
    }
    if (
      s.gjkIterations !== p.gjkIterations ||
      s.gjkTolerance !== p.gjkTolerance ||
      s.epaIterations !== p.epaIterations ||
      s.epaTolerance !== p.epaTolerance
    )
      this.query = new ConvexQuery({
        iterations: s.gjkIterations,
        tolerance: s.gjkTolerance,
        penetrationIterations: s.epaIterations,
        penetrationTolerance: s.epaTolerance,
      });
    this.settings = s;
  }
  get description() {
    return describeBroadPhase(this.active);
  }
  get generationDistance() {
    const s = this.settings;
    return s.collisionMargin + Math.max(0, s.contactOffset, s.restOffset);
  }
  bounds(f: BroadPhaseBounds, n: number): BroadPhaseBounds {
    const padding =
      this.settings.aabbExtension + (this.generationDistance + this.settings.satTolerance) / 2;
    if (!padding) return f;
    while (this.padded.size < n) this.padded.append();
    const out = this.padded.fields;
    for (let i = 0; i < n; i++) {
      out.extentX[i] = f.extentX[i]! + padding;
      out.extentY[i] = f.extentY[i]! + padding;
      out.extentZ[i] = f.extentZ[i]! + padding;
    }
    return { ...f, ...out };
  }
}
