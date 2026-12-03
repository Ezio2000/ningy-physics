import { ContractError, ValidationError } from "@ningy/physics-core";
import type { WasmArena } from "../wasm/arena.js";
import { type WasmInstance, type WasmModule, wasmApi } from "../wasm/wasm-api.js";

/**
 * Host-side handle of one worker. The platform layer creates it (Web
 * Workers, Node worker threads, mini-game workers), so this package uses
 * no platform API.
 */
export interface WorkerChannel {
  post(message: unknown): void;
  listen(handler: (message: unknown) => void): void;
  terminate(): void;
}

/**
 * Starts a worker that evaluates `entry`, a JavaScript expression for a
 * function `(post, listen) => void`, and calls it with the worker's
 * messaging: `post(message)` sends to the host, `listen(handler)` receives.
 * For Node:
 *
 *   (entry) => {
 *     const worker = new Worker(`const { parentPort } = require("node:worker_threads");
 *       (${entry})((m) => parentPort.postMessage(m), (h) => parentPort.on("message", h));`,
 *       { eval: true });
 *     return { post: (m) => worker.postMessage(m), listen: (h) => worker.on("message", h),
 *              terminate: () => void worker.terminate() };
 *   }
 */
export type WorkerSpawner = (entry: string) => WorkerChannel;

// Control block layout (Int32 slots), followed by f64 arguments.
const GENERATION = 0;
const PENDING = 1;
const JOB = 2;
const COUNT = 3;
const ERROR = 4;
const MAX_ARGS = 16;
const CONTROL_INTS = 8;
const CONTROL_BYTES = CONTROL_INTS * 4 + MAX_ARGS * 8;

/**
 * Worker entry: instantiates the module on the shared memory, then waits on
 * the generation counter and runs `functions[job](begin, end, ...args)` on
 * its slice of `[0, count)`. Must be self-contained: it runs from source.
 */
function workerEntry(
  post: (message: unknown) => void,
  listen: (h: (m: unknown) => void) => void,
): void {
  listen((message) => {
    const init = message as {
      module: object;
      memory: { buffer: SharedArrayBuffer };
      functions: string[];
      control: number;
      index: number;
      workers: number;
    };
    const api = (
      globalThis as unknown as {
        WebAssembly: {
          instantiate: (
            m: object,
            i: object,
          ) => Promise<{ exports: Record<string, (...a: number[]) => void> }>;
        };
      }
    ).WebAssembly;
    void api.instantiate(init.module, { env: { memory: init.memory } }).then((instance) => {
      const ints = new Int32Array(init.memory.buffer, init.control, 8);
      const args = new Float64Array(init.memory.buffer, init.control + 32, 16);
      const kernels = init.functions.map((name) => instance.exports[name]!);
      // Read the generation before reporting ready: a job may follow at once.
      let seen = Atomics.load(ints, 0);
      post("ready");
      for (;;) {
        Atomics.wait(ints, 0, seen);
        seen = Atomics.load(ints, 0);
        const job = Atomics.load(ints, 2);
        if (job < 0) return;
        const count = Atomics.load(ints, 3);
        // Slice index + 1: the calling thread takes slice 0.
        const slices = init.workers + 1;
        const begin = Math.floor((count * (init.index + 1)) / slices);
        const end = Math.floor((count * (init.index + 2)) / slices);
        try {
          kernels[job]!(begin, end, ...args);
        } catch {
          Atomics.store(ints, 4, 1);
        }
        Atomics.sub(ints, 1, 1);
      }
    });
  });
}

/**
 * Runs exported functions of one WebAssembly module as parallel loops over
 * a shared memory (fork–join). Every function takes `(begin, end, ...args)`
 * and must only write outputs of its own index range. The calling thread
 * runs the first slice and then spins until the workers finish: the main
 * thread of a browser may not block, and kernels are short.
 */
export class WasmWorkerPool {
  private disposed = false;

  private constructor(
    private readonly channels: readonly WorkerChannel[],
    private readonly instance: WasmInstance,
    private readonly functions: readonly string[],
    private readonly ints: Int32Array,
    private readonly args: Float64Array,
  ) {}

  /** Number of threads a loop is split across (workers + the caller). */
  get threads(): number {
    return this.channels.length + 1;
  }

  /**
   * Instantiates `module` on the shared memory of `arena` here and in
   * `workers` workers. The control block is allocated from `arena`.
   */
  static async create(options: {
    readonly module: WasmModule;
    readonly arena: WasmArena;
    readonly functions: readonly string[];
    readonly workers: number;
    readonly spawn: WorkerSpawner;
  }): Promise<WasmWorkerPool> {
    const api = wasmApi();
    if (api === undefined) throw new ContractError("WebAssembly is not available");
    const { module, arena, functions, workers, spawn } = options;
    if (!Number.isInteger(workers) || workers < 1) {
      throw new ValidationError("workers", "expected a positive integer");
    }
    if (!(arena.memory.buffer instanceof SharedArrayBuffer)) {
      throw new ContractError("A worker pool needs a shared memory");
    }
    const control = arena.allocate(CONTROL_BYTES, 8);
    const memory = arena.memory;
    const instance = await api.instantiate(module, { env: { memory } });
    const ints = new Int32Array(memory.buffer, control, CONTROL_INTS);
    const args = new Float64Array(memory.buffer, control + CONTROL_INTS * 4, MAX_ARGS);
    const channels: WorkerChannel[] = [];
    const ready: Promise<void>[] = [];
    for (let index = 0; index < workers; index++) {
      const channel = spawn(workerEntry.toString());
      channels.push(channel);
      ready.push(
        new Promise((resolve) => {
          channel.listen((message) => {
            if (message === "ready") resolve();
          });
        }),
      );
      channel.post({ module, memory, functions: [...functions], control, index, workers });
    }
    await Promise.all(ready);
    return new WasmWorkerPool(channels, instance, functions, ints, args);
  }

  /** Runs `name(begin, end, ...args)` over `[0, count)` split evenly across the threads. */
  parallelFor(name: string, count: number, args: readonly number[]): void {
    if (this.disposed) throw new ContractError("The worker pool is disposed");
    const job = this.functions.indexOf(name);
    if (job < 0) throw new ContractError(`Function "${name}" is not in the pool`);
    if (args.length > MAX_ARGS) throw new ContractError(`At most ${MAX_ARGS} arguments`);
    const ints = this.ints;
    for (let i = 0; i < MAX_ARGS; i++) this.args[i] = args[i] ?? 0;
    Atomics.store(ints, JOB, job);
    Atomics.store(ints, COUNT, count);
    Atomics.store(ints, ERROR, 0);
    Atomics.store(ints, PENDING, this.channels.length);
    Atomics.add(ints, GENERATION, 1);
    Atomics.notify(ints, GENERATION);
    const end = Math.floor(count / this.threads);
    try {
      (this.instance.exports[name] as (...a: number[]) => void)(0, end, ...args);
    } finally {
      // Also when this thread's slice traps: the next call reuses the
      // control block, so the workers must finish this job first.
      while (Atomics.load(ints, PENDING) !== 0) {
        // Spin: kernels are short and the browser main thread cannot wait.
      }
    }
    if (Atomics.load(ints, ERROR) !== 0) {
      throw new ContractError(`Kernel "${name}" failed in a worker`);
    }
  }

  /** Stops the workers. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    Atomics.store(this.ints, JOB, -1);
    Atomics.add(this.ints, GENERATION, 1);
    Atomics.notify(this.ints, GENERATION);
    for (const channel of this.channels) channel.terminate();
  }
}
