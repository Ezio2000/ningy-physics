import { StrictMath } from "../math/strict-math.js";
/** splitmix32 step; expands one seed word into well-distributed state words. */
function splitMix32(state: { value: number }): number {
  state.value = (state.value + 0x9e3779b9) | 0;
  let z = state.value;
  z = Math.imul(z ^ (z >>> 16), 0x85ebca6b);
  z = Math.imul(z ^ (z >>> 13), 0xc2b2ae35);
  return (z ^ (z >>> 16)) >>> 0;
}

const TWO_POW_32_INV = 1 / 4294967296;

/**
 * Deterministic xoshiro128** generator. Integer arithmetic via `Math.imul`
 * gives bit-identical sequences on every conforming JavaScript engine, which
 * determinism tests and replays rely on. The full state is four 32-bit words
 * and can be saved and restored for snapshots.
 */
export class SeededRandom {
  private s0 = 0;
  private s1 = 0;
  private s2 = 0;
  private s3 = 0;

  constructor(seed = 1) {
    this.reseed(seed);
  }

  reseed(seed: number): void {
    const state = { value: seed | 0 };
    this.s0 = splitMix32(state);
    this.s1 = splitMix32(state);
    this.s2 = splitMix32(state);
    this.s3 = splitMix32(state);
  }

  /** Uniform unsigned 32-bit integer. */
  nextUint32(): number {
    const result = Math.imul(rotl(Math.imul(this.s1, 5), 7), 9) >>> 0;
    const t = this.s1 << 9;
    this.s2 ^= this.s0;
    this.s3 ^= this.s1;
    this.s1 ^= this.s2;
    this.s0 ^= this.s3;
    this.s2 ^= t;
    this.s3 = rotl(this.s3, 11);
    return result;
  }

  /** Uniform double in [0, 1) with 32 bits of randomness. */
  nextFloat(): number {
    return this.nextUint32() * TWO_POW_32_INV;
  }

  /** Uniform double in [min, max). */
  range(min: number, max: number): number {
    return min + (max - min) * this.nextFloat();
  }

  /** Uniform integer in [min, maxExclusive). Precondition: range below 2^32. */
  int(min: number, maxExclusive: number): number {
    return min + Math.floor(this.nextFloat() * (maxExclusive - min));
  }

  /**
   * Standard normal sample via the Box–Muller transform, with StrictMath so
   * the sequence is the same on every JavaScript engine.
   */
  gaussian(): number {
    const u = 1 - this.nextFloat();
    const v = this.nextFloat();
    return Math.sqrt(-2 * StrictMath.log(u)) * StrictMath.cos(2 * Math.PI * v);
  }

  /** Copies the generator state into `out` (length >= 4). */
  saveState(out: Uint32Array = new Uint32Array(4)): Uint32Array {
    out[0] = this.s0;
    out[1] = this.s1;
    out[2] = this.s2;
    out[3] = this.s3;
    return out;
  }

  restoreState(state: ArrayLike<number>): void {
    this.s0 = (state[0] ?? 0) | 0;
    this.s1 = (state[1] ?? 0) | 0;
    this.s2 = (state[2] ?? 0) | 0;
    this.s3 = (state[3] ?? 0) | 0;
  }
}

function rotl(x: number, k: number): number {
  return (x << k) | (x >>> (32 - k));
}
