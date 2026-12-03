import {
  decodeIdentity,
  readWorldSnapshot,
  type WorldSnapshot,
  type EntitySnapshot,
  type StatefulStorage,
  type StoreCodec,
} from "./snapshot.js";
import { ArchetypeStorage } from "../storage/archetypes.js";
import type { NumericSchema } from "@ningy/physics-memory";
import { SystemScheduler } from "../system/scheduler.js";
import { WorldResources } from "../resource/resources.js";
import { EventQueue } from "../event/event-queue.js";
import { CompiledQuery } from "../query/compiled-query.js";
import { copyStateValue, HandleTable, type Handle } from "@ningy/physics-core";
import {
  Component,
  TagComponent,
  SharedComponent,
  BufferComponent,
  type ComponentSchema,
  type ComponentStorage,
} from "../component/component.js";

export type EntityId = Handle<"entity">;
export interface Query {
  readonly all?: readonly ComponentStorage[];
  readonly any?: readonly ComponentStorage[];
  readonly none?: readonly ComponentStorage[];
  readonly optional?: readonly ComponentStorage[];
}

function matchesAny(stores: readonly ComponentStorage[], key: number): boolean {
  for (const store of stores) if (store.index.rowOf(key) >= 0) return true;
  return false;
}

/** Entity identity and component lifetime for one world. Structural mutations are deferred during iteration. */
export class World {
  reserveEntities(capacity: number): void {
    this.membership.index.reserve(capacity);
  }
  private entities = new HandleTable<"entity">();
  private readonly membership = new TagComponent("entities");
  readonly systems = new SystemScheduler<World>();
  readonly resources = new WorldResources();
  readonly events = new EventQueue<{ type: "created" | "destroyed"; entity: EntityId }>();
  private readonly names = new Map<string, ComponentStorage>();
  private readonly stores = new Set<ComponentStorage>([this.membership]);
  private readonly commands: (() => void)[] = [];
  private depth = 0;
  private isFlushing = false;

  private readonly codecs = new Map<ComponentStorage, StoreCodec<ComponentStorage>>();
  registerCodec<S extends ComponentStorage>(store: S, codec: StoreCodec<S>): void {
    this.requireIdle();
    this.requireStore(store);
    this.codecs.set(store, codec as StoreCodec<ComponentStorage>);
  }
  captureEntities(): EntitySnapshot {
    this.requireIdle();
    if (this.commands.length || this.isFlushing)
      throw new Error("Flush structural commands before snapshot");
    return {
      handles: this.entities.snapshot(),
      order: Array.from({ length: this.size }, (_, i) => this.membership.index.keyAt(i)),
    };
  }
  restoreEntities(input: unknown): void {
    this.requireIdle();
    if (this.size || this.commands.length || this.isFlushing)
      throw new Error("Entity restore requires a fresh world");
    const s = decodeIdentity(input),
      ids = new HandleTable<"entity">();
    ids.restore(s.handles);
    if (
      s.order.length !== ids.size ||
      new Set(s.order).size !== ids.size ||
      s.order.some((k) => !ids.at(k))
    )
      throw new RangeError("Invalid live entity permutation");
    this.entities = ids;
    for (const k of s.order) this.membership.add(k);
  }
  private archives() {
    const names = new Map([...this.names].map(([k, v]) => [v, k]));
    return [...this.stores]
      .filter((s) => s !== this.membership)
      .map((store) => {
        let codec = this.codecs.get(store);
        if (!codec) {
          const s = store as Partial<StatefulStorage>;
          if (!s.stateKind || !s.captureState || !s.loadState)
            throw new Error("Register a snapshot codec for the custom component store");
          codec = {
            kind: s.stateKind,
            save: () => s.captureState!(),
            load: (_, value, validate) => s.loadState!(value, validate),
          };
        }
        return { name: names.get(store) ?? null, store, codec };
      });
  }
  snapshot(): WorldSnapshot {
    const entities = this.captureEntities();
    if (this.events.pending) throw new Error("Dispatch pending ECS events before snapshot");
    return {
      format: "ningy-ecs",
      version: 1,
      entities,
      systems: this.systems.sequence(),
      resources: this.resources.captureState(),
      stores: this.archives().map(({ name, store, codec }) => ({
        name,
        kind: codec.kind,
        state: copyStateValue(codec.save(store)),
      })),
    };
  }
  /** Build a fresh world. The factory re-registers component codecs, systems, and resource keys. */
  static fromSnapshot(input: unknown, setup: (world: World) => void): World {
    const s = readWorldSnapshot(input),
      world = new World();
    setup(world);
    world.restoreEntities(s.entities);
    const archives = world.archives();
    if (
      archives.length !== s.stores.length ||
      JSON.stringify(s.systems) !== JSON.stringify(world.systems.sequence())
    )
      throw new RangeError("Snapshot registry differs");
    archives.forEach(({ name, store, codec }, i) => {
      const entry = s.stores[i]!;
      if (name !== entry.name || codec.kind !== entry.kind)
        throw new RangeError("Snapshot component schema differs");
      codec.load(store, entry.state, (key) => {
        world.entityAt(key);
      });
      for (let row = 0; row < store.index.size; row++) world.entityAt(store.index.keyAt(row));
    });
    world.resources.restore(s.resources);
    return world;
  }
  get size(): number {
    return this.entities.size;
  }
  create(): EntityId {
    this.requireIdle();
    const entity = this.entities.allocate();
    this.membership.add(entity.index);
    if (this.events.observed) this.events.emit({ type: "created", entity });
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
    if (this.events.observed) this.events.emit({ type: "destroyed", entity });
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
  component<T>(schema?: ComponentSchema<T>): Component<T> {
    return this.named(schema?.name, () => this.register(Component<T>, schema));
  }
  tag(name: string): TagComponent {
    return this.named(name, () => this.register(TagComponent, name));
  }
  shared<T>(
    schema: ComponentSchema<T>,
    identity: (value: T) => string | number,
  ): SharedComponent<T> {
    return this.named(schema.name, () => this.register(SharedComponent<T>, schema, identity));
  }
  buffer<T>(name: string, parse?: (value: unknown) => T): BufferComponent<T> {
    return this.named(name, () => this.register(BufferComponent<T>, name, parse));
  }
  addTag(entity: EntityId, tag: TagComponent): void {
    this.requireIdle();
    this.requireStore(tag);
    tag.add(this.require(entity));
  }
  archetypes<S extends Readonly<Record<string, NumericSchema>>>(
    name: string,
    schema: S,
    chunkSize = 256,
  ): ArchetypeStorage<S> {
    return this.named(name, () =>
      this.register(
        ArchetypeStorage<S>,
        schema,
        chunkSize,
        (run: () => void) => this.readBatch(run),
        (key: number) => {
          this.requireIdle();
          this.entityAt(key);
        },
      ),
    );
  }
  private readBatch(run: () => void): void {
    this.depth++;
    try {
      run();
    } finally {
      this.depth--;
    }
  }
  lookup(name: string): ComponentStorage | undefined {
    return this.names.get(name);
  }
  private named<S extends ComponentStorage>(name: string | undefined, create: () => S): S {
    if (name !== undefined && (!name || this.names.has(name)))
      throw new Error("Duplicate or empty component name");
    const store = create();
    if (name !== undefined) this.names.set(name, store);
    return store;
  }
  compile(query: Query): CompiledQuery {
    const frozen = {
      all: [...(query.all ?? [])],
      any: [...(query.any ?? [])],
      none: [...(query.none ?? [])],
      optional: [...(query.optional ?? [])],
    };
    for (const store of [...frozen.all, ...frozen.any, ...frozen.none, ...frozen.optional])
      this.requireStore(store);
    const sources = [
      ...new Set([this.membership, ...frozen.all, ...frozen.any, ...frozen.none]),
    ].map((s) => s.index);
    return new CompiledQuery(
      sources,
      (visit) => this.forEach(frozen, visit),
      (key) => this.entityAt(key),
      (run) => this.readBatch(run),
    );
  }
  update(): void {
    this.flush();
    this.systems.run(this);
    this.flush();
    this.events.dispatch();
  }
  set<T>(entity: EntityId, component: Component<T>, value: T): void {
    this.requireStore(component);
    const key = this.require(entity);
    if (component.index.rowOf(key) < 0) this.requireIdle();
    component.set(key, value);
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
    for (const store of [...all, ...any, ...none, ...(query.optional ?? [])])
      this.requireStore(store);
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
