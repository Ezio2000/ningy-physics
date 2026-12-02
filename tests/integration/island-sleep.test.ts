import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  circle,
  sphere,
  halfSpace2D,
  halfSpace3D,
  box3D,
  sampleWorld,
} from "@ningy/physics";
it("sleeps jointed stacks as units, keeps a shared floor out of connectivity, and propagates an external impulse", () => {
  const w = createWorld2D({ timeStep: 0.01, sleepDelay: 0.1 });
  const floor = w.createBody({ type: "static", shape: halfSpace2D([0, 1]) }),
    a = w.createBody({ shape: circle(0.5), position: [0, 0.5] }),
    b = w.createBody({ shape: circle(0.5), position: [0, 1.5] }),
    other = w.createBody({ shape: circle(0.5), position: [5, 0.5] });
  w.createDistanceJoint({ bodyA: a, bodyB: b });
  for (let i = 0; i < 100; i++) w.step();
  expect(w.islandCount).toBe(2);
  expect(w.sleepingBodyCount).toBe(3);
  expect(w.isBodySleeping(floor)).toBe(false);
  const before = w.getBody(other);
  w.applyImpulse(b, [1, 0]);
  expect(w.isBodySleeping(a)).toBe(false);
  expect(w.isBodySleeping(other)).toBe(true);
  w.step();
  expect(w.getBody(other)).toEqual(before);
  w.destroyBody(floor);
  expect(w.isBodySleeping(other)).toBe(false);
  w.step();
  expect(w.getBody(other).velocity[1]).toBeLessThan(0);
});
it("wakes a sleeping body when hit by an awake body, and excludes sensors from islands", () => {
  const w = createWorld3D({ timeStep: 0.02, sleepDelay: 0.05, gravity: [0, 0, 0] });
  const a = w.createBody({ shape: sphere(0.5) }),
    sensor = w.createBody({ shape: sphere(1), collider: { sensor: true } });
  for (let i = 0; i < 10; i++) w.step();
  expect(w.isBodySleeping(a)).toBe(true);
  expect(w.islandCount).toBe(2);
  w.createBody({ shape: sphere(0.5), position: [-1.05, 0, 0], velocity: [4, 0, 0] });
  w.step();
  expect(w.isBodySleeping(a)).toBe(false);
  expect(w.getBody(a).velocity[0]).toBeGreaterThan(0);
  expect(w.isBodySleeping(sensor)).toBe(true);
});
it("preserves active free fall, wakes on gravity edits, and reports physical sleep counters", () => {
  const w = createWorld3D({ timeStep: 0.01, gravity: [0, -0.001, 0], sleepDelay: 0.02 });
  const a = w.createBody({ shape: box3D([1, 0.5, 0.4]), position: [0, 10, 0] });
  for (let i = 0; i < 10; i++) w.step();
  expect(w.isBodySleeping(a)).toBe(false);
  w.configure({ gravity: [0, 0, 0] });
  for (let i = 0; i < 10; i++) w.step();
  expect(w.isBodySleeping(a)).toBe(true);
  w.configure({ gravity: [0, -9.81, 0] });
  w.step();
  expect(w.getBody(a).velocity[1]).toBeCloseTo(-0.0981);
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const metrics = sampleWorld(w);
  expect(metrics.activeBodies).toBe(1);
  expect(metrics.islands).toBe(1);
});
it("wakes joined endpoints when changing or removing a joint and when a slot is recycled", () => {
  const w = createWorld3D({ timeStep: 0.02, gravity: [0, 0, 0], sleepDelay: 0.04 });
  const a = w.createBody({}),
    b = w.createBody({ position: [1, 0, 0] });
  const j = w.createDistanceJoint({ bodyA: a, bodyB: b });
  for (let i = 0; i < 8; i++) w.step();
  expect(w.sleepingBodyCount).toBe(2);
  w.configureJoint(j, { length: 1.2 });
  expect(w.sleepingBodyCount).toBe(0);
  for (let i = 0; i < 30; i++) w.step();
  w.destroyJoint(j);
  expect(w.islandCount).toBe(2);
  expect(w.sleepingBodyCount).toBe(0);
  w.destroyBody(a);
  const replacement = w.createBody({});
  expect(replacement.index).toBe(a.index);
  expect(w.islandCount).toBe(2);
});
it("wakes a resting object when a moving kinematic collider enters its island", () => {
  const w = createWorld2D({ gravity: [0, 0], timeStep: 0.05, sleepDelay: 0.05 });
  const resting = w.createBody({ shape: circle(0.5) });
  for (let i = 0; i < 3; i++) w.step();
  expect(w.isBodySleeping(resting)).toBe(true);
  w.createBody({ type: "kinematic", shape: circle(0.5), position: [-1.1, 0], velocity: [4, 0] });
  w.step();
  expect(w.getBody(resting).velocity[0]).toBeGreaterThan(3.9);
  expect(w.isBodySleeping(resting)).toBe(false);
});
