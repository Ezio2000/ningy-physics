import { ValidationError } from "@ningy/physics-core";

/**
 * Fixed-timestep accumulator ("Fix Your Timestep", Fiedler 2004). Frame time
 * is scaled, clamped and accumulated; whole steps are consumed and the
 * remainder yields an interpolation factor for rendering. At most
 * `maxSteps` run per frame; leftover whole steps are discarded so a slow
 * frame cannot trigger ever more work.
 */
export class FixedTimestep {
  private accumulator = 0;

  /** Interpolation factor in [0, 1) between the last two simulated states. */
  get alpha(): number {
    return this.accumulator;
  }

  /**
   * Adds frame time and returns how many fixed steps to run now. The
   * accumulator is expressed in units of steps, so changing `step` between
   * frames does not reinterpret already accumulated time.
   */
  advance(
    frameDelta: number,
    step: number,
    timeScale: number,
    maxFrameDelta: number,
    maxSteps: number,
  ): number {
    const delta = Math.min(Math.max(frameDelta, 0), maxFrameDelta) * timeScale;
    this.accumulator += delta / step;
    let steps = Math.floor(this.accumulator);
    this.accumulator -= steps;
    if (steps > maxSteps) steps = maxSteps;
    return steps;
  }

  /** The accumulated fraction of a step (memento). */
  saveState(): number {
    return this.accumulator;
  }

  loadState(accumulator: number): void {
    if (!(accumulator >= 0 && accumulator < 1)) {
      throw new ValidationError("accumulator", "expected a fraction of a step in [0, 1)");
    }
    this.accumulator = accumulator;
  }

  reset(): void {
    this.accumulator = 0;
  }
}
