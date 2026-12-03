/** Typed event channel token; one token works across worlds. */
export interface EventType<T> {
  readonly name: string;
  /** Phantom member carrying the payload type; never set at runtime. */
  readonly payload?: T;
}

export function defineEvent<T>(name: string): EventType<T> {
  return { name };
}

/**
 * Ordered event buffer. Producers decide when it is cleared (for example at
 * the start of each physics step), so readers see every event of the period
 * in send order.
 */
export class EventQueue<T> {
  private readonly events: T[] = [];

  get size(): number {
    return this.events.length;
  }

  send(event: T): void {
    this.events.push(event);
  }

  at(index: number): T | undefined {
    return this.events[index];
  }

  forEach(visit: (event: T, index: number) => void): void {
    for (let i = 0; i < this.events.length; i++) visit(this.events[i]!, i);
  }

  /** Visits all events, then clears the queue. */
  drain(visit: (event: T) => void): void {
    for (let i = 0; i < this.events.length; i++) visit(this.events[i]!);
    this.events.length = 0;
  }

  clear(): void {
    this.events.length = 0;
  }

  /** Copies the pending events (memento); the event objects are shared. */
  saveState(): T[] {
    return [...this.events];
  }

  loadState(events: readonly T[]): void {
    this.events.length = 0;
    for (const item of events) this.events.push(item);
  }
}
