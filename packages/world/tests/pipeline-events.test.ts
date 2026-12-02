import { expect, it } from "vitest";
import { createWorld2D, PhysicsWorld2D, simulationStages } from "../src/index.js";
import { circle, halfSpace2D } from "@ningy/physics-geometry";
it("orders named stages across barriers, restores them and rejects cycles before mutating physics", () => {
  const w = createWorld2D({ gravity: [0, 0] }),
    id = w.createBody({ mass: 2 });
  const calls: string[] = [];
  const install = (world: PhysicsWorld2D) => {
    const body = world.resolveBody(id.index, id.generation);
    world.registerStage({
      name: "read",
      stage: "force-evaluation",
      after: ["push"],
      step: () => calls.push("read"),
    });
    world.registerStage({
      name: "push",
      stage: "force-evaluation",
      step: () => {
        calls.push("push");
        world.applyForce(body, [4, 0]);
      },
    });
  };
  install(w);
  const undo = w.registerStage({
    name: "bad",
    stage: "before-step",
    after: ["read"],
    step: () => {
      throw Error("must not run");
    },
  });
  expect(() => w.step()).toThrow();
  expect(w.getBody(id).velocity).toEqual([0, 0]);
  undo();
  expect(w.stageSequence()).toEqual(["push", "read"]);
  w.step();
  expect(calls).toEqual(["push", "read"]);
  expect(w.getBody(id).velocity[0]).toBeCloseTo(2 / 60);
  const next = PhysicsWorld2D.fromSnapshot(w.snapshot(), {}, install);
  next.step();
  w.step();
  expect(next.snapshot()).toEqual(w.snapshot());
});
it("measures real checkpoints with an injected clock, including zero-work stages and repeated substeps", () => {
  const w = createWorld2D({ substeps: 2 });
  let ticks = 0;
  const timer = w.startProfiling(() => ticks++);
  w.step();
  expect(Object.keys(timer.latest.stages).sort()).toEqual([...simulationStages].sort());
  expect(Object.values(timer.latest.stages).reduce((a, b) => a + b, 0)).toBeLessThanOrEqual(
    timer.latest.total,
  );
  expect(timer.latest.stages.motion).toBe(2);
  w.stopProfiling();
  expect(w.stepTimings).toBeUndefined();
});
it("dispatches one manifold transition across substeps, preserves history and distinguishes recycled bodies", () => {
  const w = createWorld2D({ gravity: [0, 0], substeps: 3 }),
    a = w.createBody({ type: "static", shape: circle(1), collider: { sensor: true } }),
    b = w.createBody({ shape: circle(0.5) });
  const events = w.events;
  let deliveries = 0;
  events.listen(() => deliveries++);
  w.step();
  expect(events.drain().map((e) => e.kind)).toEqual(["trigger-enter"]);
  w.step();
  expect(events.drain().map((e) => e.kind)).toEqual(["trigger-stay"]);
  const next = PhysicsWorld2D.fromSnapshot(w.snapshot());
  next.step();
  expect(next.events.drain().map((e) => e.kind)).toEqual(["trigger-stay"]);
  w.destroyBody(b);
  const c = w.createBody({ shape: circle(0.4) });
  expect(c.index).toBe(b.index);
  w.step();
  const e = events.drain();
  expect(e.map((i) => i.kind)).toEqual(["trigger-exit", "trigger-enter"]);
  expect(e[0]).toMatchObject({ a, b });
  expect(e[1]).toMatchObject({ a, b: c });
  expect(deliveries).toBe(3);
});
it("reports physical sleep, wake, contact and break events at tick boundaries", () => {
  const w = createWorld2D({ timeStep: 0.01, sleepDelay: 0.02 }),
    ground = w.createBody({ type: "static", shape: halfSpace2D([0, 1]) }),
    b = w.createBody({ shape: circle(0.5), position: [0, 0.5] }),
    q = w.events;
  w.step();
  expect(q.drain().some((e) => e.kind === "contact-begin")).toBe(true);
  const got = [];
  for (let i = 0; i < 8; i++) {
    w.step();
    got.push(...q.drain());
  }
  expect(got.some((e) => e.kind === "body-sleep")).toBe(true);
  w.applyImpulse(b, [0, 2]);
  w.step();
  expect(q.drain().map((e) => e.kind)).toContain("body-wake");
  const joint = w.createDistanceJoint({ bodyA: ground, bodyB: b, length: 0.1, breakForce: 0.001 });
  w.step();
  expect(q.drain()).toContainEqual(expect.objectContaining({ kind: "joint-break", joint }));
});
