import { copyStateValue, integer, RingBuffer, type StateValue } from "@ningy/physics-core";
import { openWorld, saveWorld, type RigidWorld, type RestoreOptions } from "../snapshot/world.js";
export interface Checkpoint {
  readonly tick: number;
  readonly archive: Uint8Array;
}
/** Bounded fixed-tick checkpoints. Saving after rollback drops the abandoned future. */
export class RollbackHistory {
  private readonly entries: RingBuffer<Checkpoint>;
  constructor(capacity = 120) {
    this.entries = new RingBuffer(capacity);
  }
  get size(): number {
    return this.entries.size;
  }
  save(world: RigidWorld): void {
    const entry = { tick: world.stepCount, archive: saveWorld(world) };
    while (this.entries.size && this.entries.at(this.entries.size - 1).tick >= entry.tick)
      this.entries.popBack();
    this.entries.overwrite(entry);
  }
  atOrBefore(tick: number): Checkpoint | undefined {
    integer(tick, 0, Number.MAX_SAFE_INTEGER, "tick");
    for (let i = this.entries.size - 1; i >= 0; i--) {
      const entry = this.entries.at(i);
      if (entry.tick <= tick) return { tick: entry.tick, archive: entry.archive.slice() };
    }
    return undefined;
  }
  discardAfter(tick: number): void {
    while (this.entries.size && this.entries.at(this.entries.size - 1).tick > tick)
      this.entries.popBack();
  }
}
/** Inputs are applied before their numbered tick. Replaying to t returns the boundary before inputs at t. */
export class ReplayTimeline {
  private readonly initial: Checkpoint;
  private readonly history: RollbackHistory;
  private events: { tick: number; input: StateValue }[] = [];
  constructor(
    world: RigidWorld,
    capacity = 120,
    private readonly restoreWorld: typeof openWorld = openWorld,
  ) {
    this.initial = { tick: world.stepCount, archive: saveWorld(world) };
    this.history = new RollbackHistory(capacity);
  }
  checkpoint(world: RigidWorld): void {
    if (world.stepCount < this.initial.tick) throw new RangeError("Checkpoint predates timeline");
    this.history.save(world);
  }
  append(tick: number, input: unknown): void {
    integer(
      tick,
      this.events[this.events.length - 1]?.tick ?? this.initial.tick,
      Number.MAX_SAFE_INTEGER,
      "input tick",
    );
    this.events.push({ tick, input: copyStateValue(input) });
    this.history.discardAfter(tick);
  }
  truncate(tick: number): void {
    integer(tick, this.initial.tick, Number.MAX_SAFE_INTEGER, "branch tick");
    this.events = this.events.filter((e) => e.tick < tick);
    this.history.discardAfter(tick);
  }
  replay(
    target: number,
    apply: (world: RigidWorld, input: StateValue) => void,
    options: RestoreOptions = {},
  ): RigidWorld {
    integer(target, this.initial.tick, Number.MAX_SAFE_INTEGER, "target tick");
    const point = this.history.atOrBefore(target) ?? this.initial;
    if (point.tick < this.initial.tick) throw new RangeError("Checkpoint predates timeline");
    const w = this.restoreWorld(point.archive, options);
    let i = 0;
    while (i < this.events.length && this.events[i]!.tick < w.stepCount) i++;
    while (w.stepCount < target) {
      while (i < this.events.length && this.events[i]!.tick === w.stepCount)
        apply(w, copyStateValue(this.events[i++]!.input));
      w.step();
    }
    return w;
  }
}
