import { type Entity, ValidationError } from "@ningy/physics-core";
import type { ComponentStorage, ComponentType } from "../../component/component-type.js";
import { EntityRows, type EntityRowsState } from "@ningy/physics-memory";

/**
 * Component holding arbitrary JavaScript values in a dense array. Suitable
 * for references, strings and variable-length buffers; numeric data that
 * systems scan in bulk belongs in a SoA component instead.
 */
export class ObjectComponentStorage<T> implements ComponentStorage<T> {
  private readonly rows: EntityRows;
  private readonly values: T[] = [];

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

  /** Value of `entity`, or `undefined` when absent. */
  get(entity: Entity): T | undefined {
    const row = this.rows.rowOf(entity);
    return row < 0 ? undefined : this.values[row];
  }

  /** Value at `row`. Precondition: `row < size`. */
  valueAt(row: number): T {
    return this.values[row]!;
  }

  /** Replaces the value of a present entity and records the change. */
  set(entity: Entity, value: T, tick: number): void {
    const row = this.rows.rowOf(entity);
    if (row < 0) throw new RangeError(`Entity ${entity} has no component value to replace`);
    this.values[row] = value;
    this.rows.markChanged(row, tick);
  }

  insert(entity: Entity, init: T, tick: number): void {
    this.rows.insert(entity, tick);
    this.values.push(init);
  }

  remove(entity: Entity): boolean {
    const row = this.rows.remove(entity);
    if (row < 0) return false;
    const last = this.values.pop()!;
    if (row < this.values.length) this.values[row] = last;
    return true;
  }

  changedTick(row: number): number {
    return this.rows.changedTick(row);
  }

  markChanged(row: number, tick: number): void {
    this.rows.markChanged(row, tick);
  }

  /** Copies rows and the value list; the values themselves are shared, not cloned. */
  saveState(): { readonly rows: EntityRowsState; readonly values: readonly T[] } {
    return { rows: this.rows.saveState(), values: [...this.values] };
  }

  loadState(state: { readonly rows: EntityRowsState; readonly values: readonly T[] }): void {
    if (state.rows.entities.length !== state.values.length) {
      throw new ValidationError("components", "entity and value counts differ");
    }
    this.rows.loadState(state.rows);
    this.values.length = 0;
    for (const item of state.values) this.values.push(item);
  }
}

/** Defines a component that stores one JavaScript value per entity. */
export function defineObjectComponent<T>(
  name: string,
  initialCapacity?: number,
): ComponentType<ObjectComponentStorage<T>> {
  return { name, createStorage: () => new ObjectComponentStorage<T>(initialCapacity) };
}
