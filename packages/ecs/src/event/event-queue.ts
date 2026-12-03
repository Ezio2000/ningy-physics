import { aggregateError } from "@ningy/physics-core";

/** Queued observer delivery. Events emitted by callbacks belong to the next dispatch. */
export class EventQueue<T> {
  private listeners: readonly ((event: T) => void)[] = [];
  private queued: T[] = [];
  private delivering = false;
  get observed(): boolean {
    return this.listeners.length !== 0;
  }
  get pending(): number {
    return this.queued.length;
  }
  subscribe(listener: (event: T) => void): () => void {
    const registration = (e: T) => listener(e);
    this.listeners = [...this.listeners, registration];
    return () => {
      this.listeners = this.listeners.filter((f) => f !== registration);
    };
  }
  emit(event: T): void {
    if (this.observed) this.queued.push(event);
  }
  dispatch(): void {
    if (this.delivering) throw new Error("Event dispatch already active");
    if (!this.queued.length) return;
    this.delivering = true;
    const batch = this.queued;
    this.queued = [];
    const listeners = this.listeners;
    const errors: unknown[] = [];
    try {
      for (const e of batch)
        for (const f of listeners)
          try {
            f(e);
          } catch (error) {
            errors.push(error);
          }
    } finally {
      this.delivering = false;
    }
    if (errors.length) throw aggregateError(errors, "Event delivery failed");
  }
}
