import { Worker } from "node:worker_threads";
import { expect, it } from "vitest";
import {
  createWorld3D,
  PhysicsWorld3D,
  WorkerPool,
  stateHash,
  sphere,
  box3D,
  type WorkerReply,
} from "@ningy/physics";
function pool() {
  return new WorkerPool(
    () => {
      const lane = new Worker(new URL("../../examples/compute/node-worker.mjs", import.meta.url), {
        execArgv: [],
      });
      return {
        post: (m) => lane.postMessage(m),
        listen(fn: (r: WorkerReply) => void, fail: (e: Error) => void) {
          const exit = (n: number) => fail(new Error("Exit " + n));
          lane.on("message", fn);
          lane.on("error", fail);
          lane.on("exit", exit);
          return () => {
            lane.off("message", fn);
            lane.off("error", fail);
            lane.off("exit", exit);
          };
        },
        terminate: () => lane.terminate(),
      };
    },
    { workerCount: 3, batchSize: 4, parallelThreshold: 0 },
  );
}
it("matches a serial tick bit-for-bit across independent constrained islands on actual Node workers", async () => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2, sleepingEnabled: false });
  for (let i = 0; i < 32; i++) {
    const a = w.createBody({ position: [i * 3, 0, 0], shape: sphere(0.2) }),
      b = w.createBody({ position: [i * 3, 1, 0] }),
      c = w.createBody({ position: [i * 3, 2, 0], velocity: [1, 0, 0.2] });
    w.createDistanceJoint({ bodyA: a, bodyB: b, length: 0.9, compliance: 0.005 });
    w.createDistanceJoint({ bodyA: b, bodyB: c, length: 0.9, compliance: 0.005 });
  }
  const parallel = PhysicsWorld3D.fromSnapshot(w.snapshot()),
    workers = pool();
  try {
    const promise = parallel.stepAsync(workers);
    expect(() => parallel.applyImpulse(parallel.bodyAt(0), [1, 0, 0])).toThrow(/worker/);
    await promise;
    w.step();
    for (let i = 0; i < 15; i++) {
      await parallel.stepAsync(workers);
      w.step();
    }
    expect(stateHash(parallel.snapshot())).toBe(stateHash(w.snapshot()));
    expect(workers.statistics().workers).toBe(3);
    expect(workers.statistics().chunks).toBeGreaterThan(300);
  } finally {
    await workers.dispose();
  }
});
it("keeps CCD motion segments and color barriers deterministic across runs", async () => {
  const w = createWorld3D({ timeStep: 0.1, gravity: [0, 0, 0], ccdMode: "sweep" });
  w.createBody({ type: "static", shape: box3D([0.05, 1, 1]) });
  w.createBody({
    shape: sphere(0.2),
    position: [-3, 0, 0],
    velocity: [65, 0, 0],
    collider: { restitution: 1 },
  });
  const a = w.createBody({ position: [0, 4, 0] }),
    b = w.createBody({ position: [1, 4, 0] }),
    c = w.createBody({ position: [2, 4, 0] });
  w.createDistanceJoint({ bodyA: a, bodyB: b, length: 0.7 });
  w.createDistanceJoint({ bodyA: b, bodyB: c, length: 0.7 });
  const replica = PhysicsWorld3D.fromSnapshot(w.snapshot()),
    p = pool();
  try {
    for (let i = 0; i < 5; i++) {
      await w.stepAsync(p, "colors");
      await replica.stepAsync(p, "colors");
    }
    expect(replica.snapshot()).toEqual(w.snapshot());
    expect(w.getBody(w.bodyAt(1)).velocity[0]).toBeLessThan(0);
  } finally {
    await p.dispose();
  }
});
