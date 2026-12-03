import type { Entity } from "@ningy/physics-core";
import type { ComponentStorage, ComponentType } from "../../component/component-type.js";
import { EntityRows, type EntityRowsState } from "@ningy/physics-memory";

/** Data-less marker component; membership is the information. */
export class TagStorage implements ComponentStorage<undefined> {
  private readonly rows: EntityRows;

  constructor(initialCapacity = 64) {
    this.rows = new EntityRows(initialCapacity);
  }

  get size(): number {
    return this.rows.size;
  }

  get version(): number {
    return this.rows.version;
  }

  has(entity: Entity): boolean {
    return this.rows.has(entity);
  }

  rowOf(entity: Entity): number {
    return this.rows.rowOf(entity);
  }

  entityAt(row: number): Entity {
    return this.rows.entityAt(row);
  }

  insert(entity: Entity, _init: undefined, tick: number): void {
    this.rows.insert(entity, tick);
  }

  remove(entity: Entity): boolean {
    return this.rows.remove(entity) >= 0;
  }

  changedTick(row: number): number {
    return this.rows.changedTick(row);
  }

  markChanged(row: number, tick: number): void {
    this.rows.markChanged(row, tick);
  }

  saveState(): EntityRowsState {
    return this.rows.saveState();
  }

  loadState(state: EntityRowsState): void {
    this.rows.loadState(state);
  }
}

/** Defines a marker component. */
export function defineTag(name: string, initialCapacity?: number): ComponentType<TagStorage> {
  return { name, createStorage: () => new TagStorage(initialCapacity) };
}
