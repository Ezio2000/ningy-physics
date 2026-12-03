import { Worker } from "node:worker_threads";
import { describe, expect, it } from "vitest";
import { ContractError } from "@ningy/physics-core";
import {
  Code,
  F64,
  I32,
  V128,
  WasmArena,
  WasmModuleBuilder,
  WasmWorkerPool,
  type WorkerSpawner,
  detectCompute,
  wasmApi,
} from "@ningy/physics-compute";

const api = wasmApi()!;

/** Node adapter for the platform-free worker pool. */
const spawnNode: WorkerSpawner = (entry) => {
  const worker = new Worker(
    `const { parentPort } = require("node:worker_threads");
     (${entry})((m) => parentPort.postMessage(m), (h) => parentPort.on("message", h));`,
    { eval: true },
  );
  return {
    post: (message) => worker.postMessage(message),
    listen: (handler) => worker.on("message", handler),
    terminate: () => void worker.terminate(),
  };
};

/** scale(begin, end, ptr, factor): x[i] *= factor for i in [begin, end). */
function scaleKernel(): Code {
  // Params: 0 begin, 1 end, 2 ptr, 3 factor; local 4 = address.
  return new Code()
    .block()
    .loop()
    .get(0)
    .get(1)
    .i32GeS()
    .brIf(1)
    .get(2)
    .get(0)
    .i32(3)
    .i32Shl()
    .i32Add()
    .tee(4)
    .get(4)
    .f64Load()
    .get(3)
    .f64Mul()
    .f64Store()
    .get(0)
    .i32(1)
    .i32Add()
    .set(0)
    .br(0)
    .end()
    .end();
}

describe("WebAssembly module builder", () => {
  it("builds scalar kernels over an imported memory", async () => {
    const bytes = new WasmModuleBuilder()
      .importMemory(1, 4)
      .addFunction("scale", [I32, I32, I32, F64], [], [I32], scaleKernel())
      .addFunction(
        "hypot",
        [F64, F64],
        [F64],
        [],
        new Code().get(0).get(0).f64Mul().get(1).get(1).f64Mul().f64Add().f64Sqrt(),
      )
      .build();
    expect(api.validate(bytes)).toBe(true);
    const memory = new api.Memory({ initial: 1, maximum: 4 });
    const instance = await api.instantiate(await api.compile(bytes), { env: { memory } });
    const arena = new WasmArena(memory, 4);
    const ptr = arena.allocate(8 * 5, 8);
    arena.f64(ptr, 5).set([1, 2, 3, 4, 5]);
    (instance.exports.scale as (...a: number[]) => void)(1, 4, ptr, 2.5);
    expect([...arena.f64(ptr, 5)]).toEqual([1, 5, 7.5, 10, 5]);
    expect((instance.exports.hypot as (a: number, b: number) => number)(3, 4)).toBe(5);
    // The arena grows the memory and refuses to exceed its limit.
    arena.allocate(65536 * 2);
    expect(memory.buffer.byteLength).toBe(65536 * 3);
    expect(() => arena.allocate(65536 * 2)).toThrow(ContractError);
  });

  it("builds f64x2 SIMD code", async () => {
    // Adds two f64x2 vectors from memory and stores the sum.
    const code = new Code().get(2).get(0).v128Load().get(1).v128Load().f64x2Add().v128Store();
    const bytes = new WasmModuleBuilder()
      .importMemory(1, 1)
      .addFunction("add2", [I32, I32, I32], [], [], code)
      .addFunction(
        "lane",
        [F64],
        [F64],
        [],
        new Code().get(0).f64x2Splat().f64x2Sqrt().f64x2ExtractLane(1),
      )
      .addFunction("probe", [], [V128], [], new Code().f64(1).f64x2Splat())
      .build();
    expect(api.validate(bytes)).toBe(true);
    const memory = new api.Memory({ initial: 1, maximum: 1 });
    const instance = await api.instantiate(await api.compile(bytes), { env: { memory } });
    const f = new Float64Array(memory.buffer, 0, 6);
    f.set([1, 2, 10, 20]);
    (instance.exports.add2 as (...a: number[]) => void)(0, 16, 32);
    expect([f[4], f[5]]).toEqual([11, 22]);
    expect((instance.exports.lane as (x: number) => number)(9)).toBe(3);
    expect(() => new Code().block().finish()).toThrow(ContractError);
  });

  it("detects the host's features", () => {
    expect(detectCompute()).toEqual({ wasm: true, simd: true, sharedMemory: true });
  });
});

describe("worker pool", () => {
  it("splits a kernel across workers on shared memory", async () => {
    const bytes = new WasmModuleBuilder()
      .importMemory(1, 16, true)
      .addFunction("scale", [I32, I32, I32, F64], [], [I32], scaleKernel())
      .build();
    const memory = new api.Memory({ initial: 1, maximum: 16, shared: true });
    const arena = new WasmArena(memory, 16);
    const count = 10_001;
    const ptr = arena.allocate(count * 8, 8);
    const pool = await WasmWorkerPool.create({
      module: await api.compile(bytes),
      arena,
      functions: ["scale"],
      workers: 3,
      spawn: spawnNode,
    });
    try {
      expect(pool.threads).toBe(4);
      const values = arena.f64(ptr, count);
      for (let i = 0; i < count; i++) values[i] = i;
      for (let round = 0; round < 50; round++) pool.parallelFor("scale", count, [ptr, 1.01]);
      const view = arena.f64(ptr, count);
      for (let i = 0; i < count; i += 997) {
        let expected = i;
        for (let round = 0; round < 50; round++) expected *= 1.01;
        expect(view[i]).toBe(expected);
      }
      expect(view[count - 1]).toBeGreaterThan(count - 1);
      expect(() => pool.parallelFor("missing", 1, [])).toThrow(ContractError);
    } finally {
      pool.dispose();
    }
    expect(() => pool.parallelFor("scale", 1, [ptr, 1])).toThrow(ContractError);
  });

  it("lets the workers finish before rethrowing a trap on the calling thread", async () => {
    // Params: 0 begin, 1 end, 2 ptr; local 3 = counter. The calling thread's
    // slice (begin 0) loads out of bounds; the worker spins, then marks ptr.
    const kernel = new Code()
      .get(0)
      .i32Eqz()
      .if()
      .i32(-1)
      .i32Load()
      .drop()
      .end()
      .block()
      .loop()
      .get(3)
      .i32(20_000_000)
      .i32GeS()
      .brIf(1)
      .get(3)
      .i32(1)
      .i32Add()
      .set(3)
      .br(0)
      .end()
      .end()
      .get(2)
      .i32(1)
      .i32Store();
    const bytes = new WasmModuleBuilder()
      .importMemory(1, 16, true)
      .addFunction("mark", [I32, I32, I32], [], [I32], kernel)
      .build();
    const memory = new api.Memory({ initial: 1, maximum: 16, shared: true });
    const arena = new WasmArena(memory, 16);
    const ptr = arena.allocate(4, 4);
    const pool = await WasmWorkerPool.create({
      module: await api.compile(bytes),
      arena,
      functions: ["mark"],
      workers: 1,
      spawn: spawnNode,
    });
    try {
      expect(() => pool.parallelFor("mark", 2, [ptr])).toThrow(/out of bounds/);
      expect(new Int32Array(memory.buffer, ptr, 1)[0]).toBe(1);
    } finally {
      pool.dispose();
    }
  });
});
