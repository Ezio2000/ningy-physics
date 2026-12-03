import type { Entity } from "@ningy/physics-core";
import type { ComponentStorage, ComponentType, InitOf } from "../component/component-type.js";

/** Operations a command buffer replays; implemented by the world. */
export interface CommandTarget {
  isAlive(entity: Entity): boolean;
  despawn(entity: Entity): void;
  add<S extends ComponentStorage>(entity: Entity, type: ComponentType<S>, init: InitOf<S>): void;
  remove(entity: Entity, type: ComponentType): boolean;
}

const OP_DESPAWN = 0;
const OP_ADD = 1;
const OP_REMOVE = 2;
const OP_RUN = 3;
type Op = typeof OP_DESPAWN | typeof OP_ADD | typeof OP_REMOVE | typeof OP_RUN;

/**
 * Records structural changes for later, in-order replay. Queries and storage
 * rows stay valid while systems iterate; the scheduler flushes the world's
 * buffer after each system.
 *
 * Despawning an entity that is already gone is a no-op, because several
 * systems commonly despawn the same entity in one frame. Adding or removing
 * components of a dead entity is a logic error and throws on replay.
 */
export class CommandBuffer {
  private readonly ops: Op[] = [];
  private readonly entities: Entity[] = [];
  private readonly types: (ComponentType | undefined)[] = [];
  private readonly payloads: unknown[] = [];

  constructor(private readonly spawner: () => Entity) {}

  get size(): number {
    return this.ops.length;
  }

  /**
   * Allocates an entity immediately (so later commands can reference it) and
   * returns it; components are attached when the buffer is applied.
   */
  spawn(): Entity {
    return this.spawner();
  }

  despawn(entity: Entity): void {
    this.record(OP_DESPAWN, entity, undefined, undefined);
  }

  add<S extends ComponentStorage>(
    entity: Entity,
    type: ComponentType<S>,
    ...init: undefined extends InitOf<S> ? [init?: InitOf<S>] : [init: InitOf<S>]
  ): void {
    this.record(OP_ADD, entity, type, init[0]);
  }

  remove(entity: Entity, type: ComponentType): void {
    this.record(OP_REMOVE, entity, type, undefined);
  }

  /** Defers an arbitrary mutation of the target. */
  run(action: (target: CommandTarget) => void): void {
    this.record(OP_RUN, 0 as Entity, undefined, action);
  }

  /** Replays and clears all commands in recording order. */
  apply(target: CommandTarget): void {
    // A throwing command still clears the buffer: replaying it (and the
    // commands before it) on every later flush would repeat the failure.
    try {
      this.replay(target);
    } finally {
      this.clear();
    }
  }

  clear(): void {
    this.ops.length = 0;
    this.entities.length = 0;
    this.types.length = 0;
    this.payloads.length = 0;
  }

  private replay(target: CommandTarget): void {
    // Commands recorded during replay (by `run` actions) are applied in the same pass.
    for (let i = 0; i < this.ops.length; i++) {
      const entity = this.entities[i]!;
      switch (this.ops[i]!) {
        case OP_DESPAWN:
          if (target.isAlive(entity)) target.despawn(entity);
          break;
        case OP_ADD:
          target.add(entity, this.types[i]!, this.payloads[i] as never);
          break;
        case OP_REMOVE:
          target.remove(entity, this.types[i]!);
          break;
        case OP_RUN:
          (this.payloads[i] as (target: CommandTarget) => void)(target);
          break;
      }
    }
  }

  private record(op: Op, entity: Entity, type: ComponentType | undefined, payload: unknown): void {
    this.ops.push(op);
    this.entities.push(entity);
    this.types.push(type);
    this.payloads.push(payload);
  }
}
