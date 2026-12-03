import { withNumericGuides } from "@ningy/physics-config";
import type { RealArray } from "@ningy/physics-core";
import { integer, finite, type StateValue } from "@ningy/physics-core";
import { alignUp } from "@ningy/physics-memory";
import { enumParameter, numberParameter } from "@ningy/physics-config";
import { scalarModule, simdModule } from "./wasm/modules.js";
import { BackendRegistry, type RegisteredBackend, type RegisteredBackendName } from "./registry.js";
const builtinSelection = enumParameter(
  ["javascript", "wasm", "wasm-simd", "auto"] as const,
  "javascript",
  { description: "Linear position backend", updatePolicy: "next-step" },
);
export type SimdMode = "auto" | "scalar" | "required";
export const computeParameters = withNumericGuides(
  {
    computeBackend: {
      ...builtinSelection,
      parse(raw: unknown): BackendSelection {
        if (typeof raw === "string" && /^custom\/[a-z][\w.-]*$/i.test(raw))
          return raw as RegisteredBackendName;
        return builtinSelection.parse(raw);
      },
    },
    simdMode: enumParameter(["auto", "scalar", "required"] as const, "auto", {
      description: "SIMD selection for automatically chosen backends",
    }),
    islandSchedulingStrategy: enumParameter(["islands", "colors"] as const, "islands", {
      description: "Parallel constraint scheduling",
    }),
    workerCount: numberParameter(2, 1, 64, { description: "Parallel worker count" }, "integer"),
    batchSize: numberParameter(
      1024,
      1,
      1048576,
      { description: "Rows per parallel task" },
      "integer",
    ),
    parallelThreshold: numberParameter(
      4096,
      0,
      0x7fffffff,
      { description: "Minimum rows for parallel dispatch" },
      "integer",
    ),
  },
  {
    workerCount: [[1, 4], [1, 16], 1],
    batchSize: [[128, 2048], [1, 8192], 1],
    parallelThreshold: [[1024, 8192], [0, 65536], 1],
  },
);
export type BackendKind = "javascript" | "wasm" | "wasm-simd";
export type BackendSelection = BackendKind | "auto" | RegisteredBackendName;
export interface PositionColumns {
  readonly x: RealArray;
  readonly y: RealArray;
  readonly z?: RealArray;
  readonly vx: RealArray;
  readonly vy: RealArray;
  readonly vz?: RealArray;
}
export interface PositionBackend {
  readonly kind: BackendKind | RegisteredBackendName;
  /** Advance validated dense rows. Mobility is zero for immovable rows and sleep is nonzero for sleeping rows. */
  advance(
    p: PositionColumns,
    count: number,
    dt: number,
    mobility: RealArray,
    sleep?: RealArray,
  ): void;
}
export function validateBatch(
  p: PositionColumns,
  count: number,
  dt: number,
  m: RealArray,
  s?: RealArray,
): void {
  finite(dt, "compute step");
  integer(
    count,
    0,
    Math.min(
      p.x.length,
      p.y.length,
      p.vx.length,
      p.vy.length,
      m.length,
      s?.length ?? Infinity,
      p.z?.length ?? Infinity,
      p.vz?.length ?? Infinity,
    ),
    "batch count",
  );
  if (!!p.z !== !!p.vz) throw new RangeError("Z position and velocity must occur together");
}
export const javascriptBackend: PositionBackend = Object.freeze({
  kind: "javascript",
  advance(p: PositionColumns, count: number, dt: number, m: RealArray, s?: RealArray) {
    validateBatch(p, count, dt, m, s);
    for (let i = 0; i < count; i++) {
      if (!m[i] || s?.[i]) continue;
      p.x[i] = p.x[i]! + dt * p.vx[i]!;
      p.y[i] = p.y[i]! + dt * p.vy[i]!;
      if (p.z) p.z[i] = p.z[i]! + dt * p.vz![i]!;
    }
  },
});
export function computeCapabilities() {
  const wasm = typeof WebAssembly !== "undefined" && WebAssembly.validate(scalarModule);
  return {
    javascript: true,
    wasm,
    simd: wasm && WebAssembly.validate(simdModule),
    sharedMemory: typeof SharedArrayBuffer !== "undefined" && typeof Atomics !== "undefined",
    webWorker: typeof Worker !== "undefined",
  };
}
/** Packed field-major staging, shared by synchronous WASM and parallel jobs. */
export class PackedPositions {
  readonly stride: number;
  readonly bytes: number;
  constructor(
    readonly count: number,
    readonly dimension: 2 | 3,
  ) {
    this.stride = alignUp(count * 8, 16);
    this.bytes = this.stride * (dimension * 2 + 2);
  }
  view(buffer: ArrayBufferLike, field: number): Float64Array {
    return new Float64Array(buffer, field * this.stride, this.count);
  }
  load(buffer: ArrayBufferLike, p: PositionColumns, m: RealArray, s?: RealArray): void {
    const n = this.count,
      d = this.dimension;
    this.view(buffer, 0).set(p.x.subarray(0, n));
    this.view(buffer, 1).set(p.y.subarray(0, n));
    this.view(buffer, d).set(p.vx.subarray(0, n));
    this.view(buffer, d + 1).set(p.vy.subarray(0, n));
    if (d === 3) {
      this.view(buffer, 2).set(p.z!.subarray(0, n));
      this.view(buffer, 5).set(p.vz!.subarray(0, n));
    }
    this.view(buffer, 2 * d).set(m.subarray(0, n));
    const flags = this.view(buffer, 2 * d + 1);
    if (s) flags.set(s.subarray(0, n));
    else flags.fill(0);
  }
  store(buffer: ArrayBufferLike, p: PositionColumns): void {
    p.x.set(this.view(buffer, 0));
    p.y.set(this.view(buffer, 1));
    if (this.dimension === 3) p.z!.set(this.view(buffer, 2));
  }
}
class WasmPositions implements PositionBackend {
  private readonly memory: WebAssembly.Memory;
  private readonly kernel: (
    p: number,
    v: number,
    m: number,
    s: number,
    n: number,
    dt: number,
  ) => void;
  constructor(readonly kind: "wasm" | "wasm-simd") {
    const instance = new WebAssembly.Instance(
      new WebAssembly.Module(kind === "wasm" ? scalarModule : simdModule),
    );
    this.memory = instance.exports.memory as WebAssembly.Memory;
    this.kernel = instance.exports.advance as typeof this.kernel;
  }
  advance(p: PositionColumns, count: number, dt: number, m: RealArray, s?: RealArray): void {
    validateBatch(p, count, dt, m, s);
    if (!count) return;
    const packed = new PackedPositions(count, p.z ? 3 : 2),
      needed = packed.bytes - this.memory.buffer.byteLength;
    if (needed > 0) this.memory.grow(Math.ceil(needed / 65536));
    const buffer = this.memory.buffer,
      d = packed.dimension,
      stride = packed.stride;
    packed.load(buffer, p, m, s);
    for (let k = 0; k < d; k++)
      this.kernel(k * stride, (k + d) * stride, 2 * d * stride, (2 * d + 1) * stride, count, dt);
    packed.store(buffer, p);
  }
}
export function createPositionBackend(
  selection: BackendSelection = "javascript",
  registry?: BackendRegistry,
  simd: SimdMode = "auto",
): PositionBackend {
  if (selection.startsWith("custom/")) {
    if (!registry) throw new Error("Missing registered compute backend " + selection);
    return registry.create(selection as RegisteredBackendName);
  }
  if (selection === "auto" && simd === "required") selection = "wasm-simd";
  if (selection === "javascript") return javascriptBackend;
  const capabilities = computeCapabilities(),
    kind =
      selection === "auto"
        ? capabilities.simd && simd !== "scalar"
          ? "wasm-simd"
          : capabilities.wasm
            ? "wasm"
            : "javascript"
        : selection;
  if (kind === "javascript") return javascriptBackend;
  if ((kind === "wasm" && capabilities.wasm) || (kind === "wasm-simd" && capabilities.simd))
    return new WasmPositions(kind);
  throw new Error("Unavailable compute backend " + selection);
}
/** Preserve backend instances and their staging memory across fixed ticks. */
export class ComputeDispatch {
  private simd: SimdMode = "auto";
  constructor(readonly registry = new BackendRegistry()) {}
  capture(): StateValue {
    return this.current.kind.startsWith("custom/")
      ? this.registry.capture(this.current as RegisteredBackend)
      : null;
  }
  load(raw: unknown): void {
    if (raw === null || raw === undefined) return;
    const b = this.registry.restore(raw);
    this.current = b;
    this.selection = b.kind;
  }
  private selection: BackendSelection = "javascript";
  private current: PositionBackend = javascriptBackend;
  resolve(next: BackendSelection, simd: SimdMode = "auto"): PositionBackend {
    if (next !== this.selection || (next === "auto" && this.simd !== simd)) {
      const backend = createPositionBackend(next, this.registry, simd);
      this.simd = simd;
      this.current = backend;
      this.selection = next;
    }
    return this.current;
  }
}
