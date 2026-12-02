import { HandleTable, type Handle } from "@ningy/physics-core";
import { Component, type ComponentStorage } from "../component/component.js";

export type EntityId = Handle<"entity">;
export interface Query {
  readonly all?: readonly ComponentStorage[];
  readonly any?: readonly ComponentStorage[];
  readonly none?: readonly ComponentStorage[];
}

function matchesAny(stores: readonly ComponentStorage[], key: number): boolean {
  for (const store of stores) if (store.index.rowOf(key) >= 0) return true;
  return false;
}

/** Entity identity and component lifetime for one world. Structural mutations are deferred during iteration. */
export class World {
  private readonly entities = new HandleTable<"entity">();
  private readonly membership = new Component<true>();
  private readonly stores = new Set<ComponentStorage>([this.membership]);
  private readonly commands: (() => void)[] = [];
  private depth = 0;
  private isFlushing = false;

  get size(): number {
    return this.entities.size;
  }
  create(): EntityId {
    this.requireIdle();
    const entity = this.entities.allocate();
    this.membership.set(entity.index, true);
    return entity;
  }
  has(entity: EntityId): boolean {
    return this.entities.has(entity);
  }
  require(entity: EntityId): number {
    return this.entities.require(entity);
  }
  entityAt(key: number): EntityId {
    const entity = this.entities.at(key);
    if (!entity) throw new RangeError("No live entity for key");
    return entity;
  }
  destroy(entity: EntityId): void {
    this.requireIdle();
    const key = this.require(entity);
    for (const store of this.stores) store.remove(key);
    this.entities.release(entity);
  }
  register<S extends ComponentStorage, Args extends unknown[]>(
    Store: new (...args: Args) => S,
    ...args: Args
  ): S {
    this.requireIdle();
    const store = new Store(...args);
    this.stores.add(store);
    return store;
  }
  component<T>(): Component<T> {
    return this.register(Component<T>);
  }
  set<T>(entity: EntityId, component: Component<T>, value: T): void {
    this.requireIdle();
    this.requireStore(component);
    component.set(this.require(entity), value);
  }
  get<T>(entity: EntityId, component: Component<T>): T | undefined {
    this.requireStore(component);
    return component.get(this.require(entity));
  }
  remove(entity: EntityId, component: ComponentStorage): void {
    this.requireIdle();
    this.requireStore(component);
    component.remove(this.require(entity));
  }
  forEach(query: Query, visit: (entity: EntityId) => void): void {
    const all = query.all ?? [],
      any = query.any ?? [],
      none = query.none ?? [];
    for (const store of [...all, ...any, ...none]) this.requireStore(store);
    const base = all.reduce((a, b) => (a.index.size <= b.index.size ? a : b), this.membership);
    this.depth++;
    try {
      rows: for (let row = 0; row < base.index.size; row++) {
        const key = base.index.keyAt(row);
        for (const store of all) if (store.index.rowOf(key) < 0) continue rows;
        if (any.length && !matchesAny(any, key)) continue;
        if (!matchesAny(none, key)) visit(this.entityAt(key));
      }
    } finally {
      this.depth--;
    }
  }
  defer(command: () => void): void {
    this.commands.push(command);
  }
  /** Execute the queued prefix in order. Commands enqueued during execution wait for the next flush. */
  flush(): void {
    this.requireIdle();
    if (this.isFlushing) throw new Error("Command flush is already running");
    this.isFlushing = true;
    const n = this.commands.length;
    let consumed = 0;
    try {
      while (consumed < n) this.commands[consumed++]!();
    } finally {
      this.commands.splice(0, consumed);
      this.isFlushing = false;
    }
  }
  private requireStore(store: ComponentStorage): void {
    if (!this.stores.has(store)) throw new Error("Foreign component store");
  }
  private requireIdle(): void {
    if (this.depth !== 0) throw new Error("Defer structural changes during a query");
  }
}
