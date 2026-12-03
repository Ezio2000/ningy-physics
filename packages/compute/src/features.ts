import { Code, V128, WasmModuleBuilder } from "./wasm/module-builder.js";
import { wasmApi } from "./wasm/wasm-api.js";

/** What the host supports; every backend except the scalar one needs some of it. */
export interface ComputeFeatures {
  readonly wasm: boolean;
  /** Fixed-width 128-bit SIMD. */
  readonly simd: boolean;
  /** Shared WebAssembly memory with Atomics (browsers need cross-origin isolation). */
  readonly sharedMemory: boolean;
}

/** Probes the host by validating tiny modules and creating a shared memory. */
export function detectCompute(): ComputeFeatures {
  const api = wasmApi();
  if (api === undefined) return { wasm: false, simd: false, sharedMemory: false };
  const simdModule = new WasmModuleBuilder()
    .addFunction("probe", [], [V128], [], new Code().f64(1).f64x2Splat())
    .build();
  const simd = api.validate(simdModule);
  let sharedMemory = false;
  if (typeof SharedArrayBuffer !== "undefined" && typeof Atomics !== "undefined") {
    try {
      const memory = new api.Memory({ initial: 1, maximum: 1, shared: true });
      sharedMemory = memory.buffer instanceof SharedArrayBuffer;
    } catch (error) {
      // Hosts without threads reject shared memories with a TypeError or
      // RangeError; that is the answer to the probe. Anything else is a bug.
      if (!(error instanceof TypeError || error instanceof RangeError)) throw error;
    }
  }
  return { wasm: true, simd, sharedMemory };
}
