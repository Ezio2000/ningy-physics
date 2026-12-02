import { ContractError, DenseArray, type Entity } from "@ningy/physics-core";
import type { ComponentStorage, ComponentType } from "../component/component-type.js";

/**
 * Query filter. An entity matches when it has every `all` component, at
 * least one `any` component (if `any` is given) and no `none` component.
 * `changed` narrows iteration to entities whose listed components changed
 * after a given tick; each `changed` component must also appear in `all`.
 * Components that are merely optional need no filter: read them with
 * `storage.rowOf(entity)`.
 */
export interface QueryDescriptor {
  readonly all?: readonly ComponentType[];
  readonly any?: readonly ComponentType[];
  readonly none?: readonly ComponentType[];
  readonly changed?: readonly ComponentType[];
}

/** Storages a query reads, resolved by the owning world. */
export interface QueryStorages {
  readonly all: readonly ComponentStorage[];
  readonly any: readonly ComponentStorage[];
  readonly none: readonly ComponentStorage[];
  readonly changed: readonly ComponentStorage[];
}

/**
 * Cached query result. The matching entity list is recomputed lazily when
 * the version of any involved storage changed, so steady-state iteration
 * costs one version comparison per storage. Recomputation scans the smallest
 * `all` storage (or the `any` storages) and probes the others in O(1).
 *
 * Structural changes made while iterating invalidate the list; defer them
 * through a command buffer.
 */
export class Query {
  private readonly matched = new DenseArray(Float64Array, 64);
  private readonly involved: readonly ComponentStorage[];
  private readonly versions: number[];
  private isStale = true;

  constructor(private readonly storages: QueryStorages) {
    if (storages.all.length === 0 && storages.any.length === 0) {
      throw new ContractError("A query needs at least one `all` or `any` component");
    }
    for (const storage of storages.changed) {
      if (!storages.all.includes(storage)) {
        throw new ContractError("Every `changed` component must also be listed in `all`");
      }
    }
    this.involved = [...storages.all, ...storages.any, ...storages.none];
    this.versions = this.involved.map(() => -1);
  }

  /** Number of matching entities. */
  get count(): number {
    this.refresh();
    return this.matched.length;
  }

  /** Matching entity at `index`. Precondition: `index < count`. */
  entityAt(index: number): Entity {
    return this.matched.get(index) as Entity;
  }

  /** True when `entity` currently matches (ignoring the `changed` filter). */
  matches(entity: Entity): boolean {
    const { all, any, none } = this.storages;
    for (const storage of all) if (!storage.has(entity)) return false;
    for (const storage of none) if (storage.has(entity)) return false;
    if (any.length === 0) return true;
    for (const storage of any) if (storage.has(entity)) return true;
    return false;
  }

  /**
   * Calls `visit` for each match. With `sinceTick >= 0` only entities whose
   * `changed` components were marked after `sinceTick` are visited.
   */
  forEach(visit: (entity: Entity) => void, sinceTick = -1): void {
    this.refresh();
    const changed = this.storages.changed;
    const data = this.matched.data;
    const n = this.matched.length;
    for (let i = 0; i < n; i++) {
      const entity = data[i]! as Entity;
      if (sinceTick >= 0 && changed.length > 0 && !changedSince(changed, entity, sinceTick))
        continue;
      visit(entity);
    }
  }

  /** Collects matching entities into `out` (cleared first) and returns it. */
  collect(out: Entity[] = []): Entity[] {
    out.length = 0;
    this.forEach((entity) => out.push(entity));
    return out;
  }

  private refresh(): void {
    let isStale = this.isStale;
    for (let i = 0; i < this.involved.length; i++) {
      const version = this.involved[i]!.version;
      if (version !== this.versions[i]) {
        this.versions[i] = version;
        isStale = true;
      }
    }
    if (!isStale) return;
    this.isStale = false;
    this.matched.clear();
    const { all, any } = this.storages;
    if (all.length > 0) {
      let base = all[0]!;
      for (const storage of all) if (storage.size < base.size) base = storage;
      this.scan(base);
    } else {
      // Union of `any` storages: count an entity at the first storage holding it.
      for (let k = 0; k < any.length; k++) this.scan(any[k]!, any.slice(0, k));
    }
  }

  private scan(base: ComponentStorage, earlier: readonly ComponentStorage[] = []): void {
    for (let row = 0; row < base.size; row++) {
      const entity = base.entityAt(row);
      if (earlier.some((storage) => storage.has(entity))) continue;
      if (this.matches(entity)) this.matched.push(entity);
    }
  }
}

function changedSince(
  storages: readonly ComponentStorage[],
  entity: Entity,
  tick: number,
): boolean {
  for (const storage of storages) {
    if (storage.changedTick(storage.rowOf(entity)) <= tick) return false;
  }
  return true;
}
