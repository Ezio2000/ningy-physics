import { ContractError } from "@ningy/physics-core";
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

interface MutableContext {
  world: World;
  deltaTime: number;
  tick: number;
  lastRunTick: number;
}

/**
 * Orders systems by their declared constraints and runs them sequentially.
 * The order is rebuilt only when systems are added or removed. After each
 * system the world's command buffer is flushed, giving every system a
 * consistent view of structural changes made by its predecessors.
 */
export class SystemScheduler {
  /** Optional observer notified around each system run. */
  observer: SchedulerObserver | undefined;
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
      context.tick = world.advanceTick();
      context.lastRunTick = this.lastRun.get(system.name) ?? 0;
      if (observer === undefined) {
        system.run(context as SystemContext);
      } else {
        observer.systemStarted(system.name);
        system.run(context as SystemContext);
        observer.systemFinished(system.name);
      }
      this.lastRun.set(system.name, context.tick);
      world.flush();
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
