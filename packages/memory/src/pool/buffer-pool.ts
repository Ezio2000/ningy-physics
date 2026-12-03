import { integer } from "@ningy/physics-core";
/** Size-class pool with a total byte budget. Borrowers own contents and initialization. */
export class BufferPool {
  private readonly bins = new Map<number, ArrayBuffer[]>();
  private readonly leased = new Map<ArrayBuffer, number>();
  private active = 0;
  private retained = 0;
  private count = 0;
  private hits = 0;
  constructor(readonly budget = Number.MAX_SAFE_INTEGER) {
    integer(budget, 1, Number.MAX_SAFE_INTEGER, "buffer budget");
  }
  acquire(minBytes: number): ArrayBuffer {
    integer(minBytes, 1, this.budget, "buffer size");
    const available = this.budget - this.active;
    if (minBytes > available) throw new RangeError("Buffer pool budget exceeded");
    const sizeClass = 2 ** Math.ceil(Math.log2(minBytes)),
      bytes = sizeClass <= available ? sizeClass : minBytes;
    const bin = this.bins.get(bytes);
    let buffer = bin?.pop();
    if (buffer) {
      this.retained -= bytes;
      this.hits++;
      if (!bin!.length) this.bins.delete(bytes);
    } else {
      this.trim(this.budget - this.active - bytes);
      buffer = new ArrayBuffer(bytes);
      this.count++;
    }
    this.leased.set(buffer, bytes);
    this.active += bytes;
    return buffer;
  }
  release(buffer: ArrayBuffer): void {
    const size = this.leased.get(buffer);
    if (size === undefined) throw new RangeError("Stale or foreign pooled buffer");
    this.leased.delete(buffer);
    this.active -= size;
    if (buffer.byteLength !== size) return; // A transferred buffer no longer owns storage on this host.
    let bin = this.bins.get(size);
    if (!bin) {
      bin = [];
      this.bins.set(size, bin);
    }
    bin.push(buffer);
    this.retained += size;
  }
  trim(toBytes = 0): void {
    integer(toBytes, 0, Number.MAX_SAFE_INTEGER, "retained bytes");
    for (const [size, bin] of this.bins) {
      while (this.retained > toBytes && bin.length) {
        bin.pop();
        this.retained -= size;
      }
      if (!bin.length) this.bins.delete(size);
      if (this.retained <= toBytes) break;
    }
  }
  statistics() {
    return {
      activeBytes: this.active,
      idleBytes: this.retained,
      allocations: this.count,
      reuses: this.hits,
    };
  }
}
