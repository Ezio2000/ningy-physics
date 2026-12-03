import {
  ContractError,
  type Entity,
  HandleTable,
  type HandleTableState,
  ValidationError,
} from "@ningy/physics-core";
import { CommandBuffer, type CommandTarget } from "../command/command-buffer.js";
import type { ComponentStorage, ComponentType, InitOf } from "../component/component-type.js";
import { EventQueue, type EventType } from "../event/event-queue.js";
import { Query, type QueryDescriptor } from "../query/query.js";
import { Resources } from "../resource/resources.js";

/** Optional initial value argument: required unless the storage accepts `undefined`. */
export type InitArgs<S> = undefined extends InitOf<S> ? [init?: InitOf<S>] : [init: InitOf<S>];

/** Plain copy of a {@link World} (see `saveState`). */
export interface WorldState {
  readonly tick: number;
  readonly entities: HandleTableState;
  /** Per component in registration order; `null` for an empty storage without memento support. */
  readonly components: readonly { readonly name: string; readonly state: unknown }[];
  readonly events: readonly { readonly name: string; readonly events: readonly unknown[] }[];
}

export interface WorldOptions {
  /** Entity slots reserved up front. */
  readonly initialEntityCapacity?: number;
}

/**
 * Entity registry with component storages, cached queries, resources,
 * events and a deferred command buffer.
 *
 * Every world is self-contained: no state is shared between worlds, so
 * several can run side by side (multi-world) with the same component tokens.
 * Public methods validate entity liveness because handles come from callers;
 * storages behind them trust that validation.
 */
export class World implements CommandTarget {
  readonly resources = new Resources();
  readonly commands: CommandBuffer;
  private readonly entities: HandleTable<"entity">;
  private readonly storages = new Map<ComponentType, ComponentStorage>();
  private readonly storageList: ComponentStorage[] = [];
  private readonly componentIds = new Map<ComponentType, number>();
  private readonly queries = new Map<string, Query>();
  private readonly eventQueues = new Map<EventType<unknown>, EventQueue<unknown>>();
  // Starts at 1 so changes made before the first system run are newer than
  // a never-run system's `lastRunTick` of 0.
  private currentTick = 1;

  constructor(options: WorldOptions = {}) {
    this.entities = new HandleTable(options.initialEntityCapacity ?? 1024);
    this.commands = new CommandBuffer(() => this.spawn());
  }

  get entityCount(): number {
    return this.entities.size;
  }

  /** Current change-detection tick. */
  get tick(): number {
    return this.currentTick;
  }

  /**
   * Advances and returns the tick. Schedulers call it after each system run,
   * so changes made between runs carry a tick newer than every `lastRunTick`.
   */
  advanceTick(): number {
    return ++this.currentTick;
  }

  spawn(): Entity {
    return this.entities.allocate();
  }

  isAlive(entity: Entity): boolean {
    return this.entities.isAlive(entity);
  }

  /** Removes every component of `entity` and invalidates the handle. */
  despawn(entity: Entity): void {
    this.requireAlive(entity);
    for (const storage of this.storageList) storage.remove(entity);
    this.entities.release(entity);
  }

  /**
   * Storage of `type` in this world, created on first use. Prefer holding the
   * returned storage in systems over repeated lookups.
   */
  storage<S extends ComponentStorage>(type: ComponentType<S>): S {
    const existing = this.storages.get(type);
    if (existing !== undefined) return existing as S;
    const storage = type.createStorage();
    this.attach(type, storage);
    return storage;
  }

  /**
   * Installs a caller-provided storage for `type` (e.g. a physics store that
   * owns its own layout). Must happen before the component is first used.
   */
  registerStorage<S extends ComponentStorage>(type: ComponentType<S>, storage: S): void {
    if (this.storages.has(type)) {
      throw new ContractError(`Component "${type.name}" already has a storage in this world`);
    }
    this.attach(type, storage);
  }

  add<S extends ComponentStorage>(
    entity: Entity,
    type: ComponentType<S>,
    ...init: InitArgs<S>
  ): void {
    this.requireAlive(entity);
    const storage = this.storage(type);
    if (storage.has(entity)) {
      throw new ContractError(`Entity ${entity} already has component "${type.name}"`);
    }
    storage.insert(entity, init[0] as InitOf<S>, this.currentTick);
  }

  /** Removes the component; returns false when the entity did not have it. */
  remove(entity: Entity, type: ComponentType): boolean {
    this.requireAlive(entity);
    return this.storages.get(type)?.remove(entity) ?? false;
  }

  has(entity: Entity, type: ComponentType): boolean {
    return this.storages.get(type)?.has(entity) ?? false;
  }

  /** Records that the component of `entity` changed at the current tick. */
  markChanged(entity: Entity, type: ComponentType): void {
    const storage = this.storages.get(type);
    const row = storage?.rowOf(entity) ?? -1;
    if (storage === undefined || row < 0) {
      throw new ContractError(`Entity ${entity} has no component "${type.name}"`);
    }
    storage.markChanged(row, this.currentTick);
  }

  /** Cached query for `descriptor`; equal descriptors share one query object. */
  query(descriptor: QueryDescriptor): Query {
    const key = this.queryKey(descriptor);
    let query = this.queries.get(key);
    if (query === undefined) {
      const resolve = (types: readonly ComponentType[] | undefined) =>
        (types ?? []).map((type) => this.storage(type));
      query = new Query({
        all: resolve(descriptor.all),
        any: resolve(descriptor.any),
        none: resolve(descriptor.none),
        changed: resolve(descriptor.changed),
      });
      this.queries.set(key, query);
    }
    return query;
  }

  /** Event queue of `type`, created on first use. */
  events<T>(type: EventType<T>): EventQueue<T> {
    let queue = this.eventQueues.get(type);
    if (queue === undefined) {
      queue = new EventQueue<unknown>();
      this.eventQueues.set(type, queue);
    }
    return queue as EventQueue<T>;
  }

  /**
   * Copies entities, component storages, pending events and the tick
   * (memento). Resources, queries and systems are not part of the state.
   * Requires an empty command buffer and unique component and event names; every
   * non-empty storage must support `saveState`.
   */
  saveState(): WorldState {
    if (this.commands.size > 0) {
      throw new ContractError("Flush deferred commands before saving the world state");
    }
    const names = new Set<string>();
    const components: { name: string; state: unknown }[] = [];
    for (const [type, storage] of this.storages) {
      if (names.has(type.name)) {
        throw new ContractError(
          `Two components are named "${type.name}"; names identify saved state`,
        );
      }
      names.add(type.name);
      if (storage.saveState !== undefined) {
        components.push({ name: type.name, state: storage.saveState() });
      } else if (storage.size === 0) {
        components.push({ name: type.name, state: null });
      } else {
        throw new ContractError(`Component "${type.name}" does not support saving state`);
      }
    }
    const events: { name: string; events: unknown[] }[] = [];
    const eventNames = new Set<string>();
    for (const [type, queue] of this.eventQueues) {
      if (eventNames.has(type.name)) {
        throw new ContractError(`Two events are named "${type.name}"; names identify saved state`);
      }
      eventNames.add(type.name);
      events.push({ name: type.name, events: queue.saveState() });
    }
    return { tick: this.currentTick, entities: this.entities.saveState(), components, events };
  }

  /**
   * Replaces entities, storages, events and tick with `state` from
   * {@link saveState}. Every component in `state` must be registered in
   * this world (by name); registered components missing from `state` must
   * be empty. Handles issued after the save become stale.
   */
  loadState(state: WorldState): void {
    if (this.commands.size > 0) {
      throw new ContractError("Flush deferred commands before loading a world state");
    }
    const byName = new Map<string, ComponentStorage>();
    for (const [type, storage] of this.storages) byName.set(type.name, storage);
    const saved = new Map(state.components.map((entry) => [entry.name, entry.state]));
    for (const name of saved.keys()) {
      if (!byName.has(name)) {
        throw new ValidationError(
          "components",
          `component "${name}" is not registered in this world`,
        );
      }
    }
    for (const [name, storage] of byName) {
      const entry = saved.get(name);
      if (entry === undefined || entry === null) {
        if (storage.size > 0 && storage.loadState === undefined) {
          throw new ContractError(`Component "${name}" holds entities and cannot be reset`);
        }
      }
    }
    const queues = new Map<string, EventQueue<unknown>>();
    for (const [type, queue] of this.eventQueues) queues.set(type.name, queue);
    for (const entry of state.events) {
      if (!queues.has(entry.name) && entry.events.length > 0) {
        throw new ValidationError(
          "events",
          `event "${entry.name}" is not registered in this world`,
        );
      }
    }
    this.entities.loadState(state.entities);
    for (const [name, storage] of byName) {
      const entry = saved.get(name);
      if (entry !== undefined && entry !== null) {
        if (storage.loadState === undefined) {
          throw new ContractError(`Component "${name}" does not support loading state`);
        }
        storage.loadState(entry);
      } else if (storage.size > 0) {
        // Registered after the save (or saved empty): empty it.
        while (storage.size > 0) storage.remove(storage.entityAt(storage.size - 1));
      }
    }
    for (const [name, queue] of queues) {
      queue.loadState(state.events.find((entry) => entry.name === name)?.events ?? []);
    }
    this.currentTick = state.tick;
  }

  /** Applies deferred commands. */
  flush(): void {
    if (this.commands.size > 0) this.commands.apply(this);
  }

  private attach(type: ComponentType, storage: ComponentStorage): void {
    this.storages.set(type, storage);
    this.storageList.push(storage);
    this.componentIds.set(type, this.componentIds.size);
  }

  private queryKey(descriptor: QueryDescriptor): string {
    const ids = (types: readonly ComponentType[] | undefined) =>
      (types ?? [])
        .map((type) => {
          this.storage(type);
          return this.componentIds.get(type)!;
        })
        .sort((a, b) => a - b)
        .join(",");
    return `${ids(descriptor.all)}|${ids(descriptor.any)}|${ids(descriptor.none)}|${ids(descriptor.changed)}`;
  }

  private requireAlive(entity: Entity): void {
    if (!this.entities.isAlive(entity)) throw new RangeError(`Entity ${entity} is not alive`);
  }
}
