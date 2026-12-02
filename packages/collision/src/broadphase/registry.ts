import { stateRecord, type StateValue } from "@ningy/physics-core";
import { AllPairs, SweepAndPrune, type BroadPhase } from "./strategies.js";
import { DynamicAabbTree } from "./dynamic-tree.js";
import { BvhBroadPhase, StaticDynamicPartition } from "./bvh.js";
import { SpatialHash, UniformGrid } from "./grid.js";
export const broadPhaseKinds = [
  "sweep-and-prune",
  "all-pairs",
  "dynamic-aabb-tree",
  "bvh",
  "spatial-hash",
  "uniform-grid",
  "static-dynamic",
] as const;
export type BroadPhaseKind = (typeof broadPhaseKinds)[number];
export interface BroadPhaseDescription {
  readonly kind: BroadPhaseKind;
  readonly options: StateValue;
}
export function describeBroadPhase(phase: BroadPhase): BroadPhaseDescription | undefined {
  if (phase.constructor === AllPairs) return { kind: "all-pairs", options: null };
  if (phase.constructor === SweepAndPrune) return { kind: "sweep-and-prune", options: null };
  if (phase.constructor === DynamicAabbTree) {
    const p = phase as DynamicAabbTree;
    return { kind: "dynamic-aabb-tree", options: { margin: p.margin } };
  }
  if (phase.constructor === BvhBroadPhase) {
    const p = phase as BvhBroadPhase;
    return {
      kind: "bvh",
      options: { leafCapacity: p.leafCapacity, rebuildThreshold: p.rebuildThreshold },
    };
  }
  if (phase.constructor === SpatialHash) {
    const p = phase as SpatialHash;
    return {
      kind: "spatial-hash",
      options: { cellSize: p.cellSize, maxCellsPerProxy: p.maxCellsPerProxy },
    };
  }
  if (phase.constructor === UniformGrid) {
    const p = phase as UniformGrid;
    return {
      kind: "uniform-grid",
      options: {
        cellSize: p.cellSize,
        maxDenseCells: p.maxDenseCells,
        maxCellsPerProxy: p.maxCellsPerProxy,
      },
    };
  }
  if (phase.constructor === StaticDynamicPartition) {
    const inner = describeBroadPhase((phase as StaticDynamicPartition).movingPhase);
    if (inner)
      return { kind: "static-dynamic", options: { kind: inner.kind, options: inner.options } };
  }
  return undefined;
}
function numeric(record: Record<string, unknown>, key: string, fallback: number) {
  if (!(key in record)) return fallback;
  const n = record[key];
  if (typeof n !== "number") throw new TypeError("Invalid broad phase parameter " + key);
  return n;
}
export function createBroadPhase(kind: BroadPhaseKind, options: unknown = null): BroadPhase {
  const o = options === null ? {} : stateRecord(options);
  switch (kind) {
    case "all-pairs":
    case "sweep-and-prune":
      if (Object.keys(o).length) throw new RangeError("Unexpected algorithm parameters");
      return kind === "all-pairs" ? new AllPairs() : new SweepAndPrune();
    case "dynamic-aabb-tree":
      return new DynamicAabbTree(numeric(o, "margin", 0.05));
    case "bvh":
      return new BvhBroadPhase(numeric(o, "leafCapacity", 4), numeric(o, "rebuildThreshold", 2));
    case "spatial-hash":
      return new SpatialHash(numeric(o, "cellSize", 1), numeric(o, "maxCellsPerProxy", 512));
    case "uniform-grid":
      return new UniformGrid(
        numeric(o, "cellSize", 1),
        numeric(o, "maxDenseCells", 262144),
        numeric(o, "maxCellsPerProxy", 512),
      );
    case "static-dynamic":
      return new StaticDynamicPartition(
        "kind" in o ? createBroadPhase(o.kind as BroadPhaseKind, o.options) : undefined,
      );
    default:
      throw new RangeError("Unknown broad phase " + String(kind));
  }
}
