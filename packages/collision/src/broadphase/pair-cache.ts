/** Track additions and removals by discrete collision-proxy keys. Pair order is canonical. */
export class PairCache {
  private readonly live = new Map<number, Map<number, number>>();
  private epoch = 0;
  private open = false;
  private count = 0;
  get size(): number {
    return this.count;
  }
  begin(): void {
    if (this.open) throw new Error("Pair pass already open");
    this.open = true;
    this.epoch++;
  }
  touch(a: number, b: number): "begin" | "persist" {
    if (
      !this.open ||
      a === b ||
      !Number.isSafeInteger(a) ||
      !Number.isSafeInteger(b) ||
      a < 0 ||
      b < 0
    )
      throw new RangeError("Invalid proxy pair");
    if (a > b) {
      const t = a;
      a = b;
      b = t;
    }
    let row = this.live.get(a);
    if (!row) {
      row = new Map();
      this.live.set(a, row);
    }
    const old = row.has(b);
    row.set(b, this.epoch);
    if (!old) this.count++;
    return old ? "persist" : "begin";
  }
  end(removed?: (a: number, b: number) => void): void {
    if (!this.open) throw new Error("No active pair pass");
    const ended: number[] = [];
    for (const [a, row] of this.live) {
      for (const [b, last] of row)
        if (last !== this.epoch) {
          ended.push(a, b);
          row.delete(b);
          this.count--;
        }
      if (!row.size) this.live.delete(a);
    }
    this.open = false;
    if (removed) for (let i = 0; i < ended.length; i += 2) removed(ended[i]!, ended[i + 1]!);
  }
}
