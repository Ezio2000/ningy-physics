import { FreeList, type FreeListSnapshot } from "../collection/free-list.js";
import { stateRecord } from "../types/state-value.js";
import { integer } from "../assertion/numbers.js";
declare const handleKind: unique symbol;
/** Stable identity for one allocation in its owning table. */
export interface Handle<Kind extends string> {
  readonly index: number;
  readonly generation: number;
  readonly [handleKind]: Kind;
}
export interface HandleSnapshot extends FreeListSnapshot {
  readonly generations: readonly number[];
}
function identity<K extends string>(index: number, generation: number): Handle<K> {
  return Object.freeze({ index, generation }) as Handle<K>;
}
/** Native object identity also distinguishes equal index/generation pairs in different worlds. */
export class HandleTable<Kind extends string> {
  private live: (Handle<Kind> | undefined)[] = [];
  private generations: number[] = [];
  private slots = new FreeList();
  get size(): number {
    return this.slots.size;
  }
  allocate(): Handle<Kind> {
    const index = this.slots.allocate(),
      generation = this.generations[index] ?? 0,
      handle = identity<Kind>(index, generation);
    this.generations[index] = generation;
    this.live[index] = handle;
    return handle;
  }
  has(handle: Handle<Kind>): boolean {
    return this.live[handle.index] === handle;
  }
  require(handle: Handle<Kind>): number {
    if (!this.has(handle)) throw new RangeError("Stale or foreign handle");
    return handle.index;
  }
  at(index: number): Handle<Kind> | undefined {
    return this.live[index];
  }
  release(handle: Handle<Kind>): void {
    const i = this.require(handle);
    if (handle.generation === Number.MAX_SAFE_INTEGER)
      throw new RangeError("Handle generation exhausted");
    this.slots.release(i);
    this.live[i] = undefined;
    this.generations[i] = handle.generation + 1;
  }
  snapshot(): HandleSnapshot {
    return { ...this.slots.snapshot(), generations: [...this.generations] };
  }
  /** Validate dependent memberships before committing the new recycling order and identities. */
  restore(
    input: unknown,
    validate?: (liveCount: number, hasSlot: (key: number) => boolean) => void,
  ): void {
    const snapshot = stateRecord(input);
    if (typeof snapshot.slots !== "number" || !Array.isArray(snapshot.free))
      throw new TypeError("Invalid handle snapshot");
    if (!Array.isArray(snapshot.generations) || snapshot.generations.length !== snapshot.slots)
      throw new RangeError("Invalid handle generations");
    const slots = FreeList.fromSnapshot({ slots: snapshot.slots, free: snapshot.free }),
      generations = Array.from(snapshot.generations, (v) =>
        integer(v, 0, Number.MAX_SAFE_INTEGER, "generation"),
      );
    const live = generations.map((g, i) => (slots.has(i) ? identity<Kind>(i, g) : undefined));
    validate?.(slots.size, (key) => slots.has(key));
    this.slots = slots;
    this.generations = generations;
    this.live = live;
  }
}
