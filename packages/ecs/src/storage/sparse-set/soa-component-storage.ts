import { type Entity, ValidationError } from "@ningy/physics-core";
import {
  type EntityRowsState,
  type SoaColumns,
  type SoaSchema,
  SoaStore,
  type SoaStoreState,
  describeFields,
} from "@ningy/physics-memory";
import type { ComponentStorage, ComponentType } from "../../component/component-type.js";
import { EntityRows } from "@ningy/physics-memory";

type FieldValue = number | readonly number[];

/** Initial field values; omitted fields start at zero. */
export type SoaInit<S extends SoaSchema> = { readonly [K in keyof S]?: FieldValue } | undefined;

/**
 * Numeric component stored as typed SoA columns. Row `r` of every column
 * belongs to `entityAt(r)`, so systems iterate `[0, size)` and read columns
 * directly without per-entity lookups.
 */
export class SoaComponentStorage<S extends SoaSchema> implements ComponentStorage<SoaInit<S>> {
  private readonly rows: EntityRows;
  private readonly store: SoaStore<S>;
  private readonly strides: ReadonlyMap<string, number>;

  constructor(schema: S, initialCapacity = 64) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(schema, { initialCapacity });
    this.strides = new Map(describeFields(schema).map((f) => [f.name, f.components]));
  }

  /** Current columns; re-read after structural changes, which may grow them. */
  get columns(): SoaColumns<S> {
    return this.store.columns;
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

  /** Adds `entity` with `init` values; vector fields take exactly `components` numbers. */
  insert(entity: Entity, init: SoaInit<S>, tick: number): void {
    if (init !== undefined) this.validate(init);
    this.rows.insert(entity, tick);
    const row = this.store.push();
    if (init === undefined) return;
    const columns = this.store.columns as Record<string, { [i: number]: number }>;
    for (const [field, value] of Object.entries(init)) {
      const column = columns[field]!;
      if (typeof value === "number") {
        column[row] = value;
      } else if (value !== undefined) {
        const stride = value.length;
        for (let k = 0; k < stride; k++) column[row * stride + k] = value[k]!;
      }
    }
  }

  private validate(init: NonNullable<SoaInit<S>>): void {
    for (const [field, value] of Object.entries(init)) {
      const stride = this.strides.get(field);
      if (stride === undefined) throw new RangeError(`Unknown component field "${field}"`);
      const length = typeof value === "number" ? 1 : (value?.length ?? stride);
      if (length !== stride) {
        throw new RangeError(`Field "${field}" expects ${stride} values, got ${length}`);
      }
    }
  }

  remove(entity: Entity): boolean {
    const row = this.rows.remove(entity);
    if (row < 0) return false;
    this.store.swapRemove(row);
    return true;
  }

  changedTick(row: number): number {
    return this.rows.changedTick(row);
  }

  markChanged(row: number, tick: number): void {
    this.rows.markChanged(row, tick);
  }

  saveState(): { readonly rows: EntityRowsState; readonly store: SoaStoreState } {
    return { rows: this.rows.saveState(), store: this.store.saveState() };
  }

  loadState(state: { readonly rows: EntityRowsState; readonly store: SoaStoreState }): void {
    if (state.rows.entities.length !== state.store.size) {
      throw new ValidationError("components", "entity and row counts differ");
    }
    this.store.loadState(state.store);
    this.rows.loadState(state.rows);
  }
}

/** Defines a numeric component with typed SoA columns. */
export function defineSoaComponent<S extends SoaSchema>(
  name: string,
  schema: S,
  initialCapacity?: number,
): ComponentType<SoaComponentStorage<S>> {
  return { name, createStorage: () => new SoaComponentStorage(schema, initialCapacity) };
}
