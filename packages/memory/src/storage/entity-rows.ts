import { DenseArray, type Entity, SparseSet, ValidationError } from "@ningy/physics-core";
import type { SoaStoreState } from "./soa-store.js";

/** State of a store keyed by entity: its row index and its SoA rows. */
export interface KeyedStoreState {
  readonly rows: EntityRowsState;
  readonly store: SoaStoreState;
}

/** Plain copy of {@link EntityRows}: entities and change ticks in row order. */
export interface EntityRowsState {
  readonly entities: Float64Array;
  readonly ticks: Float64Array;
}

/**
 * Entity → dense row index with per-row change ticks and a membership
 * version. ECS component storages and domain stores (bodies, colliders)
 * compose it to satisfy the same storage contract without depending on each
 * other. `remove` reports the swap so the owner mirrors it in its data.
 */
export class EntityRows {
  private readonly set: SparseSet;
  // Float64 keeps ticks exact up to 2^53; a Uint32 column would wrap after
  // 2^32 system runs and break `changedSince` for good.
  private readonly ticks: DenseArray<Float64Array>;
  private revision = 0;

  constructor(initialCapacity: number) {
    this.set = new SparseSet(initialCapacity);
    this.ticks = new DenseArray(Float64Array, initialCapacity);
  }

  get size(): number {
    return this.set.size;
  }

  get version(): number {
    return this.revision;
  }

  has(entity: Entity): boolean {
    return this.set.has(entity);
  }

  rowOf(entity: Entity): number {
    return this.set.rowOf(entity);
  }

  entityAt(row: number): Entity {
    return this.set.keyAt(row) as Entity;
  }

  insert(entity: Entity, tick: number): number {
    const row = this.set.insert(entity);
    this.ticks.push(tick);
    this.revision++;
    return row;
  }

  /**
   * Removes `entity`. Returns `-1` when absent, otherwise the vacated row;
   * the former last row (index `size` after the call) moved into it.
   */
  remove(entity: Entity): number {
    const row = this.set.remove(entity);
    if (row < 0) return -1;
    this.ticks.swapRemove(row);
    this.revision++;
    return row;
  }

  changedTick(row: number): number {
    return this.ticks.get(row);
  }

  markChanged(row: number, tick: number): void {
    this.ticks.set(row, tick);
  }

  /** Copies entities and ticks in row order (memento). */
  saveState(): EntityRowsState {
    return { entities: this.set.saveState(), ticks: this.ticks.saveState() };
  }

  /**
   * Replaces the rows with `state` from {@link saveState}. The version
   * still advances (it is an invalidation stamp, never rewound), so caches
   * keyed on it see the change.
   */
  loadState(state: EntityRowsState): void {
    if (state.ticks.length !== state.entities.length) {
      throw new ValidationError("rows", "entity and tick counts differ");
    }
    this.set.loadState(state.entities);
    this.ticks.loadState(state.ticks);
    this.revision++;
  }
}
