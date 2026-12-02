import { expect, it } from "vitest";
import {
  JobGraph,
  partitionConstraints,
  WorkerPool,
  runSharedTask,
  type WorkerFactory,
  type WorkerReply,
  type WorkerRequest,
} from "@ningy/physics-compute";
it("checks dependencies before launch, overlaps independent jobs and waits for surviving jobs on failure", async () => {
  const graph = new JobGraph<string[]>();
  let release!: () => void;
  const gate = new Promise<void>((r) => {
    release = r;
  });
  const events: string[] = [];
  graph.add({
    id: "b",
    run: async (log) => {
      log.push("b");
      await gate;
      log.push("b-done");
    },
  });
  graph.add({
    id: "a",
    run: (log) => {
      log.push("a");
      release();
      throw new Error("a failed");
    },
  });
  graph.add({
    id: "dependent",
    dependencies: ["a"],
    run: (log) => {
      log.push("bad");
    },
  });
  await expect(graph.execute(events, 2)).rejects.toThrow("a failed");
  expect(events).toEqual(["b", "a", "b-done"]);
  const cycle = new JobGraph();
  cycle.add({
    id: "x",
    dependencies: ["y"],
    run: () => {
      throw Error("ran");
    },
  });
  cycle.add({ id: "y", dependencies: ["x"], run: () => {} });
  await expect(cycle.execute({})).rejects.toThrow(/Cyclic/);
});
it("partitions islands and colors so only static endpoints can be shared", () => {
  const a = Float64Array.of(0, 1, 0, 3, 5),
    b = Float64Array.of(1, 2, 3, 4, 6),
    mass = Float64Array.of(0, 1, 1, 1, 1, 1, 1);
  const islands = partitionConstraints({ a, b }, 5, 7, mass, "islands");
  expect([...islands.offsets]).toEqual([0, 2, 4, 5]);
  const colors = partitionConstraints({ a, b }, 5, 7, mass, "colors");
  expect(colors.offsets).toHaveLength(3);
  for (let color = 0; color + 1 < colors.offsets.length; color++) {
    const used = new Set<number>();
    for (const i of colors.order.subarray(colors.offsets[color], colors.offsets[color + 1]))
      for (const id of [a[i]!, b[i]!])
        if (mass[id]) {
          expect(used.has(id)).toBe(false);
          used.add(id);
        }
  }
});
it("commits no partial worker output and can retry after a failed lane", async () => {
  let fail = true;
  const factory: WorkerFactory = () => {
    let receive!: (r: WorkerReply) => void, crash!: (e: Error) => void;
    return {
      listen(r, f) {
        receive = r;
        crash = f;
        return () => {};
      },
      post(m: WorkerRequest) {
        queueMicrotask(() => {
          if (fail) {
            fail = false;
            crash(new Error("lost lane"));
            return;
          }
          receive(runSharedTask(m));
        });
      },
      terminate() {},
    };
  };
  const pool = new WorkerPool(factory, { workerCount: 2, batchSize: 1, parallelThreshold: 0 });
  const p = {
      x: Float64Array.of(1, 2, 3),
      y: new Float64Array(3),
      vx: Float64Array.of(1, 1, 1),
      vy: new Float64Array(3),
    },
    m = Float64Array.of(1, 1, 1);
  await expect(pool.advance(p, 3, 1, m)).rejects.toThrow("lost lane");
  expect([...p.x]).toEqual([1, 2, 3]);
  await pool.advance(p, 3, 1, m);
  expect([...p.x]).toEqual([2, 3, 4]);
  await pool.dispose();
  await expect(pool.advance(p, 3, 1, m)).rejects.toThrow(/disposed/);
});
