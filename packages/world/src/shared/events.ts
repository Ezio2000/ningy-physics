import {
  integer,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import type { ContactBatch } from "@ningy/physics-constraints";
export interface EventIdentity {
  readonly index: number;
  readonly generation: number;
}
interface Pair {
  readonly a: EventIdentity;
  readonly b: EventIdentity;
  readonly sensor: boolean;
  impulse: number;
}
type ContactKind =
  | "contact-begin"
  | "contact-stay"
  | "contact-end"
  | "trigger-enter"
  | "trigger-stay"
  | "trigger-exit";
export type PhysicsEvent = (
  | {
      readonly kind: ContactKind;
      readonly a: EventIdentity;
      readonly b: EventIdentity;
      readonly normalImpulse: number;
    }
  | {
      readonly kind: "body-sleep" | "body-wake" | "bounds-enter" | "bounds-exit";
      readonly body: EventIdentity;
    }
  | { readonly kind: "joint-break"; readonly joint: EventIdentity }
) & { readonly tick: number; readonly substep: number };
const idKey = (id: EventIdentity) => id.index + "/" + id.generation;
const pairKey = (p: Pair) => idKey(p.a) + ":" + idKey(p.b) + (p.sensor ? "/s" : "/c");
function identity(value: unknown): EventIdentity {
  const r = stateRecord(value);
  if (typeof r.index !== "number" || typeof r.generation !== "number")
    throw new TypeError("Invalid event identity");
  return {
    index: integer(r.index, 0, Number.MAX_SAFE_INTEGER, "event index"),
    generation: integer(r.generation, 0, Number.MAX_SAFE_INTEGER, "event generation"),
  };
}
/** Pair transitions are sampled after each substep and delivered in order at the end of the tick. */
export interface WorldEventStream {
  listen(fn: (events: readonly PhysicsEvent[]) => void): () => void;
  drain(): readonly PhysicsEvent[];
}
export class WorldEvents implements WorldEventStream {
  private pairs = new Map<string, Pair>();
  private outside = new Map<string, EventIdentity>();
  private slept = new Map<string, EventIdentity>();
  private seen = new Set<string>();
  private pending: PhysicsEvent[] = [];
  private latest: readonly PhysicsEvent[] = [];
  private listeners = new Set<(events: readonly PhysicsEvent[]) => void>();
  private tick = 0;
  private substep = 0;
  listen(fn: (events: readonly PhysicsEvent[]) => void): () => void {
    this.listeners.add(fn);
    return () => {
      this.listeners.delete(fn);
    };
  }
  drain(): readonly PhysicsEvent[] {
    const batch = this.latest;
    this.latest = [];
    return batch;
  }
  begin(tick: number): void {
    this.tick = tick;
    this.substep = 0;
    this.pending = [];
    this.seen.clear();
  }
  update(
    substep: number,
    batch: ContactBatch,
    resolve: (key: number) => EventIdentity,
    sleeping: readonly EventIdentity[],
    broken: readonly EventIdentity[],
    outside: readonly EventIdentity[] = [],
  ): void {
    this.substep = substep;
    const next = new Map<string, Pair>(),
      c = batch.data.fields;
    for (let i = 0; i < batch.size; i++) {
      let a = resolve(c.keyA[i]!),
        b = resolve(c.keyB[i]!);
      if (a.index > b.index) [a, b] = [b, a];
      const pair = { a, b, sensor: !!c.sensor[i], impulse: c.normalImpulse[i]! },
        k = pairKey(pair),
        found = next.get(k);
      if (found) found.impulse += pair.impulse;
      else next.set(k, pair);
    }
    for (const [k, p] of this.pairs)
      if (!next.has(k)) {
        this.emit(p.sensor ? "trigger-exit" : "contact-end", p);
        this.seen.delete(k);
      }
    for (const [k, p] of next) {
      if (!this.pairs.has(k)) {
        this.emit(p.sensor ? "trigger-enter" : "contact-begin", p);
        this.seen.add(k);
      } else if (!this.seen.has(k)) {
        this.emit(p.sensor ? "trigger-stay" : "contact-stay", p);
        this.seen.add(k);
      }
    }
    this.pairs = next;
    const sleep = new Map(sleeping.map((id) => [idKey(id), id]));
    for (const [k, body] of sleep)
      if (!this.slept.has(k))
        this.pending.push({ kind: "body-sleep", body, tick: this.tick, substep });
    for (const [k, body] of this.slept)
      if (!sleep.has(k)) this.pending.push({ kind: "body-wake", body, tick: this.tick, substep });
    this.slept = sleep;
    const beyond = new Map(outside.map((id) => [idKey(id), id]));
    for (const [k, body] of beyond)
      if (!this.outside.has(k))
        this.pending.push({ kind: "bounds-exit", body, tick: this.tick, substep });
    for (const [k, body] of this.outside)
      if (!beyond.has(k))
        this.pending.push({ kind: "bounds-enter", body, tick: this.tick, substep });
    this.outside = beyond;
    for (const joint of broken)
      this.pending.push({ kind: "joint-break", joint, tick: this.tick, substep });
  }
  forgetBody(body: EventIdentity): void {
    this.slept.delete(idKey(body));
    this.outside.delete(idKey(body));
  }
  private emit(kind: ContactKind, p: Pair): void {
    this.pending.push({
      kind,
      a: p.a,
      b: p.b,
      normalImpulse: p.impulse,
      tick: this.tick,
      substep: this.substep,
    });
  }
  dispatch(): void {
    this.latest = Object.freeze(this.pending);
    if (this.latest.length) for (const fn of [...this.listeners]) fn(this.latest);
  }
  capture(): StateValue {
    return copyStateValue({
      pairs: [...this.pairs.values()],
      sleeping: [...this.slept.values()],
      outside: [...this.outside.values()],
    });
  }
  restore(value: unknown): void {
    const s = stateRecord(value);
    for (const raw of stateArray(s.pairs)) {
      const p = stateRecord(raw),
        a = identity(p.a),
        b = identity(p.b);
      if (
        a.index >= b.index ||
        typeof p.sensor !== "boolean" ||
        typeof p.impulse !== "number" ||
        p.impulse < 0 ||
        !Number.isFinite(p.impulse)
      )
        throw new RangeError("Invalid event pair");
      const pair = { a, b, sensor: p.sensor, impulse: p.impulse },
        key = pairKey(pair);
      if (this.pairs.has(key)) throw new RangeError("Duplicate event pair");
      this.pairs.set(key, pair);
    }
    for (const raw of stateArray(s.outside ?? [])) {
      const id = identity(raw);
      this.outside.set(idKey(id), id);
    }
    for (const raw of stateArray(s.sleeping)) {
      const id = identity(raw);
      this.slept.set(idKey(id), id);
    }
  }
}
