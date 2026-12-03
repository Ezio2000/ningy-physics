import { expect, it } from "vitest";
import { createWorld2D, circle, PhysicsWorld2D, saveWorld, openWorld } from "@ningy/physics";

it("sleeps one island with the world policy disabled, follows merges and splits, and restores its anchor", () => {
  const w = createWorld2D({ gravity: [0, 0], timeStep: 0.01, sleepingEnabled: false });
  const a = w.createBody({ shape: circle(0.2) }),
    b = w.createBody({ shape: circle(0.2), position: [3, 0] });
  w.configureIsland(a, { sleepingEnabled: true, sleepDelay: 0.02, wakeImpulseThreshold: 3 });
  for (let i = 0; i < 4; i++) w.step();
  expect(w.isBodySleeping(a)).toBe(true);
  expect(w.isBodySleeping(b)).toBe(false);
  w.applyImpulse(a, [1, 0]);
  expect(w.getBody(a).velocity).toEqual([0, 0]);
  w.configureIsland(b, { sleepDelay: 0.9, angularSleepThreshold: 1.25 });
  const j = w.createDistanceJoint({ bodyA: a, bodyB: b });
  expect(w.getIslandParameters(b).sleepDelay).toBe(0.02);
  expect(w.getIslandParameters(a).angularSleepThreshold).toBe(1.25);
  w.destroyJoint(j);
  expect(w.getIslandParameters(b).sleepDelay).toBe(0.9);
  const copy = openWorld(saveWorld(w));
  if (!(copy instanceof PhysicsWorld2D)) throw Error("dimension");
  expect(copy.getIslandParameters(copy.bodyAt(a.index))).toEqual(w.getIslandParameters(a));
  w.resetIslandParameters(a, "sleepDelay");
  expect(w.getIslandParameters(a).sleepDelay).toBe(0.5);
  w.destroyBody(a);
  const recycled = w.createBody({});
  expect(recycled.index).toBe(a.index);
  expect(w.getIslandParameters(recycled).sleepingEnabled).toBe(false);
});
it("validates island policies before applying them and rejects static anchor bodies", () => {
  const w = createWorld2D(),
    a = w.createBody({});
  w.configureIsland(a, { sleepDelay: 0.7 });
  expect(() => w.configureIsland(a, { sleepDelay: -1, sleepingEnabled: false })).toThrow();
  expect(w.getIslandParameters(a).sleepDelay).toBe(0.7);
  expect(() => w.configureIsland(w.createBody({ type: "static" }), { sleepDelay: 0.1 })).toThrow(
    /dynamic/,
  );
});
