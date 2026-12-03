import { ContractError } from "@ningy/physics-core";
import { WASM_PAGE_BYTES, type WasmMemory } from "./wasm-api.js";

/**
 * Bump allocator over a WebAssembly linear memory. Offsets are stable;
 * typed views are not (growing the memory replaces its buffer), so views
 * are created from offsets after the last {@link allocate}.
 */
export class WasmArena {
  private top: number;

  /** `base` reserves the bytes below it (for example the null page). */
  constructor(
    readonly memory: WasmMemory,
    private readonly maxPages: number,
    base = 16,
  ) {
    this.top = base;
  }

  /** Bytes in use. */
  get size(): number {
    return this.top;
  }

  /** Returns the byte offset of `bytes` new bytes aligned to `align`; grows the memory. */
  allocate(bytes: number, align = 16): number {
    const offset = Math.ceil(this.top / align) * align;
    const end = offset + bytes;
    const pages = this.memory.buffer.byteLength / WASM_PAGE_BYTES;
    const needed = Math.ceil(end / WASM_PAGE_BYTES);
    if (needed > this.maxPages) {
      throw new ContractError(`Wasm arena exceeds ${this.maxPages} pages (${end} bytes)`);
    }
    if (needed > pages) this.memory.grow(needed - pages);
    this.top = end;
    return offset;
  }

  /** Frees everything above `base`; earlier offsets become invalid. */
  reset(base = 16): void {
    this.top = base;
  }

  f64(offset: number, length: number): Float64Array {
    return new Float64Array(this.memory.buffer, offset, length);
  }

  i32(offset: number, length: number): Int32Array {
    return new Int32Array(this.memory.buffer, offset, length);
  }
}
