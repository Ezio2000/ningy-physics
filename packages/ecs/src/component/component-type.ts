import type { Entity } from "@ningy/physics-core";

/**
 * Contract every component storage fulfils so the world can manage entity
 * lifecycles and queries can join storages.
 *
 * Rows are dense in `[0, size)` but not stable: removal may move another
 * entity into the vacated row. `version` increases on every membership
 * change, which lets queries cache their results.
 */
export interface ComponentStorage<Init = unknown> {
  readonly size: number;
  readonly version: number;
  has(entity: Entity): boolean;
  /** Dense row of `entity`, or -1. */
  rowOf(entity: Entity): number;
  entityAt(row: number): Entity;
  /** Adds `entity`. Precondition: absent. */
  insert(entity: Entity, init: Init, tick: number): void;
  /** Removes `entity` if present; returns whether it was present. */
  remove(entity: Entity): boolean;
  /** World tick at which the entity's component was last inserted or marked changed. */
  changedTick(row: number): number;
  markChanged(row: number, tick: number): void;
  /**
   * Copies the storage's contents (memento) for `World.saveState`; the
   * result must stay valid after later changes to the storage. Storages
   * without it can only be saved while empty.
   */
  saveState?(): unknown;
  /** Replaces the contents with a value from {@link saveState}; advances `version`. */
  loadState?(state: unknown): void;
}

/** Value accepted by `World.add` for a storage. */
export type InitOf<S> = S extends ComponentStorage<infer I> ? I : never;

/**
 * Component token. It is a factory for the storage each world creates when
 * the component is first used, so one token works across many worlds and
 * new storage kinds plug in without changing the world (open/closed).
 */
export interface ComponentType<S extends ComponentStorage = ComponentStorage> {
  readonly name: string;
  createStorage(): S;
}

/** Any component token, for heterogeneous lists such as query filters. */
export type AnyComponentType = ComponentType;
