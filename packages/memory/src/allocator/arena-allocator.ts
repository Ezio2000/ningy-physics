import { integer } from "@ningy/physics-core";

/** Fixed scratch arena. Reset only after all consumers of outstanding views have finished. */
export class ArenaAllocator {
  readonly buffer: ArrayBuffer;
  private offset = 0;
  constructor(bytes: number) {
    this.buffer = new ArrayBuffer(integer(bytes, 1, Number.MAX_SAFE_INTEGER, "bytes"));
  }
  get usedBytes(): number {
    return this.offset;
  }
  allocate(bytes: number, alignment = 8): DataView {
    integer(bytes, 0, this.buffer.byteLength, "bytes");
    integer(alignment, 1, Number.MAX_SAFE_INTEGER, "alignment");
    const offset = Math.ceil(this.offset / alignment) * alignment;
    if (offset + bytes > this.buffer.byteLength) throw new RangeError("Arena capacity exceeded");
    this.offset = offset + bytes;
    return new DataView(this.buffer, offset, bytes);
  }
  reset(): void {
    this.offset = 0;
  }
}
