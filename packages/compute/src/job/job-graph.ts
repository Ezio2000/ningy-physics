import { PriorityQueue, integer } from "@ningy/physics-core";
export interface ComputeJob<C> {
  readonly id: string;
  readonly dependencies?: readonly string[];
  run(context: C): void | Promise<void>;
}
/** Deterministic admission order with bounded asynchronous concurrency. In-flight jobs settle before failure is returned. */
export class JobGraph<C> {
  private readonly jobs = new Map<string, ComputeJob<C>>();
  private running = false;
  add(job: ComputeJob<C>): void {
    if (this.running || !job.id || this.jobs.has(job.id))
      throw new Error("Invalid job registration");
    this.jobs.set(job.id, {
      id: job.id,
      dependencies: [...new Set(job.dependencies ?? [])],
      run: (c) => job.run(c),
    });
  }
  async execute(context: C, concurrency = 1): Promise<void> {
    integer(concurrency, 1, 1024, "job concurrency");
    if (this.running) throw new Error("Job graph already running");
    const jobs = [...this.jobs.values()],
      indices = new Map(jobs.map((j, i) => [j.id, i])),
      edges = jobs.map(() => [] as number[]),
      degrees = new Int32Array(jobs.length);
    jobs.forEach((job, i) => {
      for (const dependency of job.dependencies ?? []) {
        const from = indices.get(dependency);
        if (from === undefined) throw new Error("Unknown dependency " + dependency);
        edges[from]!.push(i);
        degrees[i] = degrees[i]! + 1;
      }
    });
    const seed = () => {
      const ready = new PriorityQueue<number>();
      degrees.forEach((n, i) => {
        if (n === 0) ready.enqueue(i, i);
      });
      return ready;
    };
    const check = seed(),
      pending = degrees.slice();
    let reached = 0;
    while (check.size) {
      const i = check.dequeue();
      reached++;
      for (const j of edges[i]!) {
        pending[j] = pending[j]! - 1;
        if (!pending[j]) check.enqueue(j, j);
      }
    }
    if (reached !== jobs.length) throw new Error("Cyclic compute job graph");
    const ready = seed();
    this.running = true;
    try {
      await new Promise<void>((resolve, reject) => {
        let active = 0,
          done = 0,
          failed = false,
          reason: unknown;
        const pump = () => {
          if (failed) {
            if (!active) reject(reason);
            return;
          }
          if (done === jobs.length) {
            resolve();
            return;
          }
          while (active < concurrency && ready.size) {
            const i = ready.dequeue();
            active++;
            Promise.resolve()
              .then(() => jobs[i]!.run(context))
              .then(
                () => {
                  done++;
                  for (const j of edges[i]!) {
                    degrees[j] = degrees[j]! - 1;
                    if (!degrees[j]) ready.enqueue(j, j);
                  }
                },
                (error) => {
                  if (!failed) {
                    failed = true;
                    reason = error;
                  }
                },
              )
              .finally(() => {
                active--;
                pump();
              });
          }
        };
        pump();
      });
    } finally {
      this.running = false;
    }
  }
}
