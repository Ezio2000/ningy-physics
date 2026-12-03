/** Monotonic milliseconds. Injected so the engine never depends on a platform timer. */
export type Clock = () => number;

/**
 * High-resolution clock when the host provides the standard `performance`
 * API (browsers, Node.js, most mini-game runtimes), `Date.now` otherwise.
 * Only statistics use it; simulation results never depend on it.
 */
export function defaultClock(): Clock {
  const performance = (globalThis as { performance?: { now(): number } }).performance;
  return performance !== undefined ? () => performance.now() : () => Date.now();
}
