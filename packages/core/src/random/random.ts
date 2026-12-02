/** xorshift32 with an explicit, serializable nonzero state. */
export class SeededRandom {
  private value: number;
  constructor(seed: number) {
    if (!Number.isInteger(seed) || seed < 1 || seed > 0xffffffff)
      throw new RangeError("Seed must be a nonzero uint32");
    this.value = seed;
  }
  get state(): number {
    return this.value;
  }
  nextUint32(): number {
    let x = this.value;
    x ^= x << 13;
    x ^= x >>> 17;
    x ^= x << 5;
    this.value = x >>> 0;
    return this.value;
  }
  next(): number {
    return this.nextUint32() / 0x100000000;
  }
}
