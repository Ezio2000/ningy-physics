import { ContractError, ValidationError } from "@ningy/physics-core";
import type { World } from "../world/world.js";
import { DependencyGraph } from "./dependency-graph.js";
import type { System, SystemContext } from "./system.js";

/**
 * Receives a notification around every system run (Observer), e.g. a
 * profiler measuring stage times. The scheduler pays one branch per system
 * while no observer is set.
 */
export interface SchedulerObserver {
  systemStarted(name: string): void;
  systemFinished(name: string): void;
}

/**
 * When the scheduler applies the world's deferred commands:
 * - `"afterEachSystem"`: after every system, so each sees its predecessors'
 *   structural changes.
 * - `"afterRun"`: once after all systems, for pipelines whose systems share
 *   derived row indices (for example a physics step) that a structural
 *   change in the middle of the run would invalidate.
 */
export type CommandFlush = "afterEachSystem" | "afterRun";

export interface SystemSchedulerOptions {
  readonly flush?: CommandFlush;
}

/** Change-detection boundaries of a scheduler: each system's last run tick. */
export type SchedulerState = readonly (readonly [name: string, tick: number])[];

interface MutableContext {
  world: World;
  deltaTime: number;
  tick: number;
  lastRunTick: number;
}

/**
 * Orders systems by their declared constraints and runs them sequentially.
 * The order is rebuilt only when systems are added or removed. The world's
 * command buffer is flushed after each system or once after the run (see
 * {@link CommandFlush}).
 */
export class SystemScheduler {
  /** Optional observer notified around each system run. */
  observer: SchedulerObserver | undefined;
  private readonly isFlushDeferred: boolean;
  private readonly systems = new Map<string, System>();
  private readonly lastRun = new Map<string, number>();
  private ordered: System[] = [];
  private isDirty = false;
  private readonly context: MutableContext = {
    world: undefined as unknown as World,
    deltaTime: 0,
    tick: 0,
    lastRunTick: 0,
  };

  constructor(options: SystemSchedulerOptions = {}) {
    this.isFlushDeferred = (options.flush ?? "afterEachSystem") === "afterRun";
  }

  add(system: System): this {
    if (this.systems.has(system.name)) {
      throw new ContractError(`System "${system.name}" is already scheduled`);
    }
    this.systems.set(system.name, system);
    this.isDirty = true;
    return this;
  }

  remove(name: string): boolean {
    const removed = this.systems.delete(name);
    if (removed) {
      this.lastRun.delete(name);
      this.isDirty = true;
    }
    return removed;
  }

  has(name: string): boolean {
    return this.systems.has(name);
  }

  /** Systems in execution order; throws on cycles or unknown dependencies. */
  get order(): readonly System[] {
    if (this.isDirty) {
      const graph = new DependencyGraph<System>();
      for (const system of this.systems.values()) graph.addNode(system.name, system);
      for (const system of this.systems.values()) {
        for (const name of system.after ?? []) graph.addEdge(name, system.name);
        for (const name of system.before ?? []) graph.addEdge(system.name, name);
      }
      this.ordered = graph.sort();
      this.isDirty = false;
    }
    return this.ordered;
  }

  /** Runs every system once against `world`. */
  run(world: World, deltaTime: number): void {
    const context = this.context;
    context.world = world;
    context.deltaTime = deltaTime;
    const observer = this.observer;
    for (const system of this.order) {
      // The run's tick is the current one; advancing afterwards gives changes
      // made after this run (by later systems or between runs) a newer tick.
      context.tick = world.tick;
      context.lastRunTick = this.lastRun.get(system.name) ?? 0;
      if (observer === undefined) {
        system.run(context as SystemContext);
      } else {
        observer.systemStarted(system.name);
        system.run(context as SystemContext);
        observer.systemFinished(system.name);
      }
      this.lastRun.set(system.name, context.tick);
      world.advanceTick();
      if (!this.isFlushDeferred) world.flush();
    }
    if (this.isFlushDeferred) world.flush();
  }

  /**
   * Copies each system's last run tick (memento). Save it with the world's
   * state: a world restored to an earlier tick needs the matching
   * boundaries, or change queries skip changes until the tick catches up.
   * Members of nested groups keep their own scheduler state.
   */
  saveState(): SchedulerState {
    return [...this.lastRun];
  }

  /**
   * Replaces the last run ticks with `state` from {@link saveState}. Systems
   * that are not scheduled are ignored; scheduled systems missing from
   * `state` count as never run.
   */
  loadState(state: SchedulerState): void {
    for (const entry of state) {
      if (
        !Array.isArray(entry) ||
        typeof entry[0] !== "string" ||
        !Number.isSafeInteger(entry[1]) ||
        entry[1] < 0
      ) {
        throw new ValidationError("scheduler", "expected [name, tick] entries");
      }
    }
    this.lastRun.clear();
    for (const [name, tick] of state) {
      if (this.systems.has(name)) this.lastRun.set(name, tick);
    }
  }
}

/**
 * Named set of systems scheduled as a single unit (Composite). Its members
 * are ordered among themselves; the group as a whole is ordered among its
 * siblings through its own `after` / `before` lists.
 */
export class SystemGroup implements System {
  readonly scheduler = new SystemScheduler();

  constructor(
    readonly name: string,
    readonly after: readonly string[] = [],
    readonly before: readonly string[] = [],
  ) {}

  add(system: System): this {
    this.scheduler.add(system);
    return this;
  }

  run(context: SystemContext): void {
    this.scheduler.run(context.world, context.deltaTime);
  }
}
