import type { Disposable } from "@ningy/physics-core";
import type { ConfigurationStore } from "../configuration/configuration-store.js";
import type { ParameterChange } from "./parameter-change.js";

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

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.unsubscribe();
  }
}
