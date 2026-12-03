import type { World } from "../world/world.js";

/**
 * Per-run context. The scheduler reuses one object across runs, so systems
 * must not retain it.
 */
export interface SystemContext {
  readonly world: World;
  /** Seconds of simulated time this run advances. */
  readonly deltaTime: number;
  /** World tick assigned to this system run; changes it marks carry this tick. */
  readonly tick: number;
  /** Tick of this system's previous run, or 0; use as `sinceTick` for change queries. */
  readonly lastRunTick: number;
}

/**
 * Unit of scheduled work. Ordering is declared with the names of systems
 * that must run before (`after`) or after (`before`) this one, which keeps
 * plug-in systems independent of each other's registration order.
 */
export interface System {
  readonly name: string;
  readonly after?: readonly string[];
  readonly before?: readonly string[];
  run(context: SystemContext): void;
}
