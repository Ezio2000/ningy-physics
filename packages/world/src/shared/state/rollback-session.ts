import { ValidationError } from "@ningy/physics-core";
import type { PhysicsWorldState } from "./world-state.js";

/** World operations rollback needs; both physics worlds provide them. */
export interface RollbackWorld {
  saveState(): PhysicsWorldState;
  loadState(state: PhysicsWorldState): void;
  /** Runs exactly one fixed step. */
  simulate(): void;
}

/** Applies one step's input (a command) to the world before that step runs. */
export type ApplyInput<TWorld, TInput> = (world: TWorld, input: TInput, step: number) => void;

export interface RollbackOptions<TWorld, TInput> {
  readonly apply: ApplyInput<TWorld, TInput>;
  /** Steps of history kept for rollback. Default 60. */
  readonly capacity?: number;
  /**
   * A state is saved every `keyframeInterval` steps; reaching a step in
   * between re-simulates from the keyframe before it. Larger intervals
   * trade memory for re-simulation time. Default 1.
   */
  readonly keyframeInterval?: number;
}

/**
 * Deterministic rollback over a physics world (Memento + Command + ring
 * buffer), as used by rollback networking: the world advances with
 * predicted inputs, and when the real input of an earlier step arrives,
 * {@link correct} returns to that step and re-simulates to the present.
 * Because loading a state and re-applying the same inputs is bit-exact,
 * the corrected present equals a run that had the real inputs all along.
 *
 * Steps are counted from the session's creation (step 0 is the state the
 * world had then).
 */
export class RollbackSession<TWorld extends RollbackWorld, TInput> {
  readonly capacity: number;
  readonly keyframeInterval: number;
  private readonly apply: ApplyInput<TWorld, TInput>;
  private readonly inputs = new Map<number, TInput>();
  private readonly keyframes = new Map<number, PhysicsWorldState>();
  private current = 0;
  private oldest = 0;

  constructor(
    readonly world: TWorld,
    options: RollbackOptions<TWorld, TInput>,
  ) {
    this.apply = options.apply;
    this.capacity = options.capacity ?? 60;
    this.keyframeInterval = options.keyframeInterval ?? 1;
    if (!Number.isInteger(this.capacity) || this.capacity < 1) {
      throw new ValidationError("capacity", "expected a positive integer");
    }
    if (!Number.isInteger(this.keyframeInterval) || this.keyframeInterval < 1) {
      throw new ValidationError("keyframeInterval", "expected a positive integer");
    }
    this.keyframes.set(0, world.saveState());
  }

  /** Index of the next step to simulate (= steps advanced so far). */
  get step(): number {
    return this.current;
  }

  /** Earliest step that {@link correct} and {@link rewind} can return to. */
  get oldestStep(): number {
    return this.oldest;
  }

  /** Input recorded for `step`, if still in the history. */
  inputAt(step: number): TInput | undefined {
    return this.inputs.get(step);
  }

  /** Records `input` for the current step, applies it and simulates the step. */
  advance(input: TInput): void {
    this.simulateStep(input);
    this.prune();
  }

  /**
   * Replaces the inputs of steps `from`, `from + 1`, … with `inputs` and
   * re-simulates to the current step (inputs reaching past it are ignored).
   * Precondition: `oldestStep <= from <= step`.
   */
  correct(from: number, inputs: readonly TInput[]): void {
    const end = this.current;
    const recorded: TInput[] = [];
    for (let step = from; step < end; step++) recorded.push(this.inputs.get(step) as TInput);
    this.rewind(from);
    for (let step = from; step < end; step++) {
      const k = step - from;
      this.simulateStep(k < inputs.length ? inputs[k]! : recorded[k]!);
    }
    this.prune();
  }

  /**
   * Returns the world to the state at the start of `step` and forgets the
   * later history. Precondition: `oldestStep <= step <= step`.
   */
  rewind(step: number): void {
    if (!Number.isInteger(step) || step < this.oldest || step > this.current) {
      throw new ValidationError(
        "step",
        `expected a step in [${this.oldest}, ${this.current}], got ${step}`,
      );
    }
    const keyframe = step - (step % this.keyframeInterval);
    const base = Math.max(keyframe, this.oldest);
    this.world.loadState(this.keyframes.get(base)!);
    for (let s = base; s < step; s++) {
      this.apply(this.world, this.inputs.get(s) as TInput, s);
      this.world.simulate();
    }
    for (let s = step; s < this.current; s++) this.inputs.delete(s);
    for (const s of [...this.keyframes.keys()]) if (s > step) this.keyframes.delete(s);
    this.current = step;
  }

  private simulateStep(input: TInput): void {
    const step = this.current;
    this.inputs.set(step, input);
    this.apply(this.world, input, step);
    this.world.simulate();
    this.current = step + 1;
    if (this.current % this.keyframeInterval === 0) {
      this.keyframes.set(this.current, this.world.saveState());
    }
  }

  /** Drops history older than `capacity` steps, keeping the keyframe that starts it. */
  private prune(): void {
    const limit = this.current - this.capacity;
    if (limit <= this.oldest) return;
    const keep = limit - (limit % this.keyframeInterval);
    for (const s of [...this.keyframes.keys()]) if (s < keep) this.keyframes.delete(s);
    for (const s of [...this.inputs.keys()]) if (s < keep) this.inputs.delete(s);
    this.oldest = keep;
  }
}

/**
 * Replays a recorded run: loads `initial` into `world`, then applies each
 * input and simulates one step. With the inputs and initial state of a
 * recording, the result equals the recorded run bit for bit.
 */
export function replay<TWorld extends RollbackWorld, TInput>(
  world: TWorld,
  initial: PhysicsWorldState,
  inputs: readonly TInput[],
  apply: ApplyInput<TWorld, TInput>,
): void {
  world.loadState(initial);
  for (let step = 0; step < inputs.length; step++) {
    apply(world, inputs[step]!, step);
    world.simulate();
  }
}
