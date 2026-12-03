import { PackedPositions } from "../backend/positions.js";
import {
  distanceFields,
  projectDistanceRow,
  type DistanceRows,
  type PointMotion,
} from "../job/distance.js";
interface SharedBase {
  readonly points: SharedArrayBuffer;
  readonly count: number;
  readonly dimension: 2 | 3;
  readonly dt: number;
  readonly batchSize: number;
}
export interface PositionTask extends SharedBase {
  readonly kind: "positions";
}
export interface DistanceTask extends SharedBase {
  readonly kind: "islands" | "colors";
  readonly locks?: SharedArrayBuffer;
  readonly roundPositions?: boolean;
  readonly roundVelocities?: boolean;
  readonly constraints: SharedArrayBuffer;
  readonly rows: number;
  readonly order: SharedArrayBuffer;
  readonly offsets: SharedArrayBuffer;
  readonly start: number;
  readonly end: number;
  readonly iterations: number;
}
export type SharedTask = PositionTask | DistanceTask;
export interface WorkerRequest {
  readonly id: number;
  readonly lane: number;
  readonly lanes: number;
  readonly queues: SharedArrayBuffer;
  readonly task: SharedTask;
}
export interface WorkerReply {
  readonly id: number;
  readonly chunks: number;
  readonly stolen: number;
  readonly error?: string;
}
export function constraintViews(buffer: SharedArrayBuffer, n: number): DistanceRows {
  return Object.fromEntries(
    distanceFields.map((field, i) => [field, new Float64Array(buffer, i * n * 8, n)]),
  ) as DistanceRows;
}
function pointViews(task: SharedTask): PointMotion {
  const layout = new PackedPositions(task.count, task.dimension),
    d = task.dimension,
    at = (n: number) => layout.view(task.points, n);
  const planar = {
    x: at(0),
    y: at(1),
    vx: at(d),
    vy: at(d + 1),
    invMass: at(2 * d),
    sleeping: at(2 * d + 1),
    ...(task.kind !== "positions" && task.locks ? { linearLock: new Uint8Array(task.locks) } : {}),
  };
  return d === 2 ? planar : { ...planar, z: at(2), vz: at(5) };
}
/** Each lane owns a range. A single CAS claims its next job even when another lane steals it. */
function claim(queues: Int32Array, lane: number): number {
  const head = 2 * lane,
    end = Atomics.load(queues, head + 1);
  for (let first = Atomics.load(queues, head); first < end; first = Atomics.load(queues, head)) {
    if (Atomics.compareExchange(queues, head, first, first + 1) === first) return first;
  }
  return -1;
}
/** Entry for a host-provided Worker. Only disjoint writable rows cross a worker barrier. */
export function runSharedTask(message: WorkerRequest): WorkerReply {
  const { task, lane, lanes } = message,
    queues = new Int32Array(message.queues),
    p = pointViews(task);
  let project: (chunk: number) => void;
  if (task.kind === "positions") {
    project = (chunk) => {
      const first = chunk * task.batchSize,
        end = Math.min(first + task.batchSize, task.count);
      for (let i = first; i < end; i++) {
        if (!p.invMass[i] || p.sleeping![i]) continue;
        p.x[i] = p.x[i]! + task.dt * p.vx[i]!;
        p.y[i] = p.y[i]! + task.dt * p.vy[i]!;
        if (p.z) p.z[i] = p.z[i]! + task.dt * p.vz![i]!;
      }
    };
  } else {
    const c = constraintViews(task.constraints, task.rows),
      order = new Uint32Array(task.order),
      offsets = new Uint32Array(task.offsets),
      invH = 1 / task.dt;
    project = (chunk) => {
      const first = task.kind === "islands" ? offsets[chunk]! : task.start + chunk * task.batchSize,
        end =
          task.kind === "islands"
            ? offsets[chunk + 1]!
            : Math.min(first + task.batchSize, task.end);
      for (let pass = 0; pass < task.iterations; pass++)
        for (let j = first; j < end; j++) {
          const row = order[j]!;
          projectDistanceRow(c, p, row, invH);
          if (task.roundPositions || task.roundVelocities) {
            for (const i of [c.a[row]!, c.b[row]!])
              if (p.invMass[i]) {
                if (task.roundPositions) {
                  p.x[i] = Math.fround(p.x[i]!);
                  p.y[i] = Math.fround(p.y[i]!);
                  if (p.z) p.z[i] = Math.fround(p.z[i]!);
                }
                if (task.roundVelocities) {
                  p.vx[i] = Math.fround(p.vx[i]!);
                  p.vy[i] = Math.fround(p.vy[i]!);
                  if (p.vz) p.vz[i] = Math.fround(p.vz[i]!);
                }
              }
          }
        }
    };
  }
  let chunks = 0,
    stolen = 0;
  while (true) {
    let worked = false;
    for (let n = 0; n < lanes; n++) {
      const chunk = claim(queues, (lane + n) % lanes);

      if (chunk < 0) continue;
      project(chunk);
      chunks++;
      if (n) stolen++;
      worked = true;
      break;
    }
    if (!worked) break;
  }
  return { id: message.id, chunks, stolen };
}
