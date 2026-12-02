import type { RealArray } from "@ningy/physics-core";
import { integer, positive } from "@ningy/physics-core";
import { Configuration, type Patch } from "@ningy/physics-config";
import {
  PackedPositions,
  computeParameters,
  javascriptBackend,
  validateBatch,
  type PositionColumns,
} from "../backend/positions.js";
import {
  partitionConstraints,
  projectDistanceRow,
  distanceFields,
  type PointMotion,
  type DistanceRows,
  type ConstraintSchedule,
} from "../job/distance.js";
import { constraintViews, type SharedTask, type WorkerRequest, type WorkerReply } from "./tasks.js";
export interface WorkerPort {
  post(message: WorkerRequest): void;
  listen(receive: (reply: WorkerReply) => void, fail: (reason: Error) => void): () => void;
  terminate(): void | Promise<unknown>;
}
export type WorkerFactory = (index: number) => WorkerPort;
class Lane {
  private pending:
    | { id: number; resolve: (reply: WorkerReply) => void; reject: (reason: Error) => void }
    | undefined;
  readonly unsubscribe: () => void;
  broken = false;
  constructor(private readonly port: WorkerPort) {
    this.unsubscribe = port.listen(
      (reply) => {
        const p = this.pending;
        if (!p || reply.id !== p.id) return;
        this.pending = undefined;
        if (reply.error) p.reject(new Error(reply.error));
        else p.resolve(reply);
      },
      (reason) => {
        this.broken = true;
        this.pending?.reject(reason);
        this.pending = undefined;
      },
    );
  }
  send(msg: WorkerRequest): Promise<WorkerReply> {
    return new Promise((resolve, reject) => {
      this.pending = { id: msg.id, resolve, reject };
      try {
        this.port.post(msg);
      } catch (e) {
        this.pending = undefined;
        this.broken = true;
        reject(e);
      }
    });
  }
  async close(): Promise<void> {
    this.unsubscribe();
    await this.port.terminate();
  }
}
const poolParameters = {
  workerCount: computeParameters.workerCount,
  batchSize: computeParameters.batchSize,
  parallelThreshold: computeParameters.parallelThreshold,
};
export interface JobStatistics {
  readonly chunks: number;
  readonly stolen: number;
  readonly workerChunks: readonly number[];
}
function shared(previous: SharedArrayBuffer | undefined, bytes: number): SharedArrayBuffer {
  if (previous && previous.byteLength >= bytes) return previous;
  return new SharedArrayBuffer(Math.max(16, bytes));
}
/** Resident worker pool. Queued batches commit caller buffers only after all workers have succeeded. */
export class WorkerPool {
  readonly configuration = new Configuration(poolParameters, "system");
  private readonly lanes: Lane[] = [];
  private tail: Promise<void> = Promise.resolve();
  private closed = false;
  private serial = 0;
  private completed = 0;
  private steals = 0;
  private batches = 0;
  statistics() {
    return {
      workers: this.lanes.length,
      launches: this.batches,
      chunks: this.completed,
      stolen: this.steals,
    };
  }
  private positionMemory: SharedArrayBuffer | undefined;
  private lockMemory: SharedArrayBuffer | undefined;
  private rowMemory: SharedArrayBuffer | undefined;
  private queueMemory: SharedArrayBuffer | undefined;
  constructor(
    private readonly factory: WorkerFactory,
    options: Patch<typeof poolParameters> = {},
  ) {
    this.configuration.update(options);
  }
  private queue<T>(run: () => Promise<T>): Promise<T> {
    if (this.closed) return Promise.reject(new Error("Worker pool disposed"));
    const next = this.tail.then(run);
    this.tail = next.then(
      () => {},
      () => {},
    );
    return next;
  }
  private async launch(task: SharedTask, chunks: number): Promise<JobStatistics> {
    const workers = this.configuration.get("workerCount");
    while (this.lanes.length > workers) await this.lanes.pop()!.close();
    for (let i = 0; i < workers; i++) {
      if (this.lanes[i]?.broken) {
        await this.lanes[i]!.close();
        this.lanes[i] = new Lane(this.factory(i));
      } else if (!this.lanes[i]) this.lanes.push(new Lane(this.factory(i)));
    }
    this.queueMemory = shared(this.queueMemory, workers * 8);
    const queue = new Int32Array(this.queueMemory, 0, workers * 2);
    for (let i = 0; i < workers; i++) {
      queue[2 * i] = Math.floor((i * chunks) / workers);
      queue[2 * i + 1] = Math.floor(((i + 1) * chunks) / workers);
    }
    const id = ++this.serial;
    // Every lane must finish writing shared storage before the next queued batch may reuse it.
    const responses = await Promise.all(
      this.lanes.map((lane, i) =>
        lane.send({ id, task, lane: i, lanes: workers, queues: this.queueMemory! }).then(
          (reply) => ({ reply }),
          (error: unknown) => ({ error }),
        ),
      ),
    );
    const workerChunks: number[] = [];
    let stolen = 0;
    for (const r of responses) {
      if ("error" in r) throw r.error;
      workerChunks.push(r.reply.chunks);
      stolen += r.reply.stolen;
    }
    if (workerChunks.reduce((a, b) => a + b, 0) !== chunks)
      throw new Error("Worker task coverage mismatch");
    this.completed += chunks;
    this.steals += stolen;
    this.batches++;
    return { chunks, stolen, workerChunks };
  }
  advance(
    p: PositionColumns,
    count: number,
    dt: number,
    mobility: RealArray,
    sleep?: RealArray,
  ): Promise<JobStatistics> {
    return this.queue(async () => {
      validateBatch(p, count, dt, mobility, sleep);
      const { batchSize, parallelThreshold } = this.configuration.resolve();
      if (count < parallelThreshold || !count) {
        javascriptBackend.advance(p, count, dt, mobility, sleep);
        return { chunks: 0, stolen: 0, workerChunks: [] };
      }
      const packed = new PackedPositions(count, p.z ? 3 : 2),
        buffer = (this.positionMemory = shared(this.positionMemory, packed.bytes));
      packed.load(buffer, p, mobility, sleep);
      const result = await this.launch(
        { kind: "positions", points: buffer, count, dimension: packed.dimension, dt, batchSize },
        Math.ceil(count / batchSize),
      );
      packed.store(buffer, p);
      return result;
    });
  }
  projectDistances(
    p: PointMotion,
    count: number,
    c: DistanceRows,
    rows: number,
    h: number,
    iterations: number,
    schedule: ConstraintSchedule = "islands",
  ): Promise<JobStatistics> {
    return this.queue(async () => {
      validateBatch(p, count, h, p.invMass, p.sleeping);
      positive(h, "distance time step");
      integer(iterations, 1, 4096, "distance iterations");
      for (const name of distanceFields)
        if (c[name].length < rows) throw new RangeError("Truncated distance rows");
      const plan = partitionConstraints(c, rows, count, p.invMass, schedule),
        { batchSize, parallelThreshold } = this.configuration.resolve();
      if (rows < parallelThreshold || !rows) {
        for (let pass = 0; pass < iterations; pass++)
          for (const i of plan.order) projectDistanceRow(c, p, i, 1 / h);
        return { chunks: 0, stolen: 0, workerChunks: [] };
      }
      const packed = new PackedPositions(count, p.z ? 3 : 2),
        points = (this.positionMemory = shared(this.positionMemory, packed.bytes)),
        constraints = (this.rowMemory = shared(this.rowMemory, 8 * rows * distanceFields.length));
      packed.load(points, p, p.invMass, p.sleeping);
      const views = constraintViews(constraints, rows);
      for (const key of distanceFields) views[key].set(c[key].subarray(0, rows));
      const order = new SharedArrayBuffer(plan.order.byteLength),
        offsets = new SharedArrayBuffer(plan.offsets.byteLength);
      new Uint32Array(order).set(plan.order);
      new Uint32Array(offsets).set(plan.offsets);
      let locks: SharedArrayBuffer | undefined;
      if (p.linearLock) {
        locks = this.lockMemory = shared(this.lockMemory, count);
        const dest = new Uint8Array(locks);
        for (let i = 0; i < count; i++) dest[i] = p.linearLock[i]!;
      }
      const task = {
        ...(locks ? { locks } : {}),
        roundPositions: p.x instanceof Float32Array,
        roundVelocities: p.vx instanceof Float32Array,
        points,
        count,
        dimension: packed.dimension,
        dt: h,
        batchSize,
        constraints,
        rows,
        order,
        offsets,
        kind: schedule,
      };
      let chunks = 0,
        stolen = 0;
      const byWorker: number[] = [];
      const run = async (start: number, end: number, n: number, passes: number) => {
        if (!n) return;
        const r = await this.launch({ ...task, start, end, iterations: passes }, n);
        chunks += r.chunks;
        stolen += r.stolen;
        r.workerChunks.forEach((v, i) => {
          byWorker[i] = (byWorker[i] ?? 0) + v;
        });
      };
      if (schedule === "islands")
        await run(0, plan.order.length, plan.offsets.length - 1, iterations);
      else
        for (let pass = 0; pass < iterations; pass++)
          for (let color = 0; color + 1 < plan.offsets.length; color++) {
            const start = plan.offsets[color]!,
              end = plan.offsets[color + 1]!;
            await run(start, end, Math.ceil((end - start) / batchSize), 1);
          }
      packed.store(points, p);
      p.vx.set(packed.view(points, packed.dimension));
      p.vy.set(packed.view(points, packed.dimension + 1));
      if (p.vz) p.vz.set(packed.view(points, 5));
      for (const k of ["lambda", "nx", "ny", "nz"] as const) c[k].set(views[k]);
      return { chunks, stolen, workerChunks: byWorker };
    });
  }
  async dispose(): Promise<void> {
    this.closed = true;
    await this.tail;
    await Promise.all(this.lanes.splice(0).map((l) => l.close()));
    this.positionMemory = this.rowMemory = this.queueMemory = undefined;
  }
}
export function webWorkerFactory(script: string): WorkerFactory {
  return () => {
    const w = new Worker(script, { type: "module" });
    return {
      post: (m) => w.postMessage(m),
      listen(receive, fail) {
        const message = (e: MessageEvent<WorkerReply>) => receive(e.data),
          error = (e: ErrorEvent) => fail(new Error(e.message));
        w.addEventListener("message", message);
        w.addEventListener("error", error);
        return () => {
          w.removeEventListener("message", message);
          w.removeEventListener("error", error);
        };
      },
      terminate: () => w.terminate(),
    };
  };
}
