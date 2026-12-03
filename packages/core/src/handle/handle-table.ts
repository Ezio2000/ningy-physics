import { ValidationError } from "../assertion/assert.js";
import { growTypedArray } from "../collection/dense-array.js";
import {
  type Handle,
  HANDLE_INDEX_LIMIT,
  MAX_HANDLE_GENERATION,
  handleGeneration,
  handleIndex,
  packHandle,
} from "./handle.js";

/** Plain copy of a {@link HandleTable} (see `saveState`). */
export interface HandleTableState {
  /** Generation per slot below the high-water mark. */
  readonly generations: Uint32Array;
  /** 1 for live slots, per slot below the high-water mark. */
  readonly alive: Uint8Array;
  /** Recyclable slots; the last entry is reused first. */
  readonly freeSlots: Int32Array;
}

/**
 * Allocates generational handles over a dense range of slot indices.
 *
 * Invariants:
 * - `alive[i] === 1` iff slot `i` currently backs a handle with generation
 *   `generations[i]`.
 * - Released slots are recycled in LIFO order so recently touched memory is
 *   reused first. A slot whose generation would exceed
 *   {@link MAX_HANDLE_GENERATION} is retired permanently instead of aliasing
 *   an old handle.
 * - `slotCount` is the high-water mark: every live index is below it.
 */
export class HandleTable<Kind extends string> {
  private generations: Uint32Array;
  private alive: Uint8Array;
  private freeSlots: Int32Array;
  private freeCount = 0;
  private highWater = 0;
  private liveCount = 0;

  constructor(initialCapacity = 64) {
    const capacity = Math.max(1, initialCapacity);
    this.generations = new Uint32Array(capacity);
    this.alive = new Uint8Array(capacity);
    this.freeSlots = new Int32Array(capacity);
  }

  /** Number of live handles. */
  get size(): number {
    return this.liveCount;
  }

  /** Exclusive upper bound of live slot indices; use for dense iteration. */
  get slotCount(): number {
    return this.highWater;
  }

  allocate(): Handle<Kind> {
    let index: number;
    if (this.freeCount > 0) {
      index = this.freeSlots[--this.freeCount]!;
    } else {
      index = this.highWater;
      if (index >= HANDLE_INDEX_LIMIT) throw new RangeError("Handle table exhausted");
      this.highWater++;
      if (index >= this.alive.length) this.grow(index + 1);
    }
    this.alive[index] = 1;
    this.liveCount++;
    return packHandle<Kind>(index, this.generations[index]!);
  }

  /** True when `handle` was issued by a table of this kind and is still live. */
  isAlive(handle: number): boolean {
    const index = handleIndex(handle);
    return (
      handle >= 0 &&
      index < this.highWater &&
      this.alive[index] === 1 &&
      this.generations[index] === handleGeneration(handle)
    );
  }

  /** Slot index of a live handle. Throws `RangeError` for stale or foreign values. */
  indexOf(handle: Handle<Kind>): number {
    if (!this.isAlive(handle)) throw new RangeError(`Stale or unknown handle ${handle}`);
    return handleIndex(handle);
  }

  /** Live handle currently occupying `index`, or `undefined`. */
  handleAt(index: number): Handle<Kind> | undefined {
    if (index < 0 || index >= this.highWater || this.alive[index] !== 1) return undefined;
    return packHandle<Kind>(index, this.generations[index]!);
  }

  release(handle: Handle<Kind>): void {
    const index = this.indexOf(handle);
    this.alive[index] = 0;
    this.liveCount--;
    const next = this.generations[index]! + 1;
    if (next > MAX_HANDLE_GENERATION) return;
    this.generations[index] = next;
    this.freeSlots[this.freeCount++] = index;
  }

  /** Copies the allocation state (memento); restoring it reissues the same handles. */
  saveState(): HandleTableState {
    return {
      generations: this.generations.slice(0, this.highWater),
      alive: this.alive.slice(0, this.highWater),
      freeSlots: this.freeSlots.slice(0, this.freeCount),
    };
  }

  /** Replaces the allocation state with `state` from {@link saveState}. */
  loadState(state: HandleTableState): void {
    const slots = state.generations.length;
    if (state.alive.length !== slots || slots > HANDLE_INDEX_LIMIT) {
      throw new ValidationError("handles", "inconsistent handle table state");
    }
    // A repeated free slot would be handed out twice; mark each one as seen.
    const isFree = new Uint8Array(slots);
    for (const slot of state.freeSlots) {
      if (!(slot >= 0 && slot < slots) || state.alive[slot] !== 0 || isFree[slot] === 1) {
        throw new ValidationError("handles", "free slot out of range, alive or repeated");
      }
      isFree[slot] = 1;
    }
    if (slots > this.alive.length) this.grow(slots);
    if (state.freeSlots.length > this.freeSlots.length) this.grow(state.freeSlots.length);
    this.generations.fill(0);
    this.alive.fill(0);
    this.generations.set(state.generations);
    this.alive.set(state.alive);
    this.freeSlots.set(state.freeSlots);
    this.freeCount = state.freeSlots.length;
    this.highWater = slots;
    let live = 0;
    for (let i = 0; i < slots; i++) live += state.alive[i]! === 1 ? 1 : 0;
    this.liveCount = live;
  }

  /** Releases every handle; all previously issued handles become stale. */
  clear(): void {
    for (let index = 0; index < this.highWater; index++) {
      if (this.alive[index] === 1) this.release(packHandle<Kind>(index, this.generations[index]!));
    }
  }

  private grow(minCapacity: number): void {
    this.generations = growTypedArray(this.generations, minCapacity, Uint32Array);
    this.alive = growTypedArray(this.alive, minCapacity, Uint8Array);
    this.freeSlots = growTypedArray(this.freeSlots, minCapacity, Int32Array);
  }
}
