import { type Disposable, ValidationError } from "@ningy/physics-core";
import type { ConfigurationStore } from "../configuration/configuration-store.js";
import type { ParameterChange } from "./parameter-change.js";

const LEVELS = new Set<unknown>(["preset", "world", "system", "group", "object"]);
const POLICIES = new Set<unknown>(["immediate", "next-step", "rebuild", "restart"]);

/**
 * Accumulates committed changes until a consumer takes them at a simulation
 * boundary (dirty-flag pattern). A world keeps one tracker and, at the start
 * of each step, re-applies the affected parameters and rebuilds caches for
 * changes with the `rebuild` policy.
 */
export class ChangeTracker implements Disposable {
  private pending: ParameterChange[] = [];
  private readonly dirtySchemas = new Set<string>();
  private readonly unsubscribe: () => void;
  private disposed = false;

  constructor(store: ConfigurationStore) {
    this.unsubscribe = store.observe((changes) => {
      for (const change of changes) {
        this.pending.push(change);
        this.dirtySchemas.add(change.schema);
      }
    });
  }

  get hasPending(): boolean {
    return this.pending.length > 0;
  }

  get isDisposed(): boolean {
    return this.disposed;
  }

  isDirty(schemaId: string): boolean {
    return this.dirtySchemas.has(schemaId);
  }

  /** Returns the accumulated changes in commit order and resets the tracker. */
  take(): readonly ParameterChange[] {
    const changes = this.pending;
    this.pending = [];
    this.dirtySchemas.clear();
    return changes;
  }

  /** Copies the pending changes in commit order (memento). */
  saveState(): ParameterChange[] {
    return [...this.pending];
  }

  /**
   * Replaces the pending changes with `changes` from {@link saveState}.
   * Entries are checked for their identifying fields (`schema`, `key`,
   * `level`, `update`); values are applied by the consumer as usual.
   */
  loadState(changes: readonly ParameterChange[]): void {
    for (const change of changes) {
      if (
        typeof change !== "object" ||
        change === null ||
        typeof change.schema !== "string" ||
        typeof change.key !== "string" ||
        !LEVELS.has(change.level) ||
        !POLICIES.has(change.update)
      ) {
        throw new ValidationError("pendingChanges", "malformed parameter change");
      }
    }
    this.pending = [...changes];
    this.dirtySchemas.clear();
    for (const change of changes) this.dirtySchemas.add(change.schema);
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.unsubscribe();
  }
}
