import { it, expect } from "vitest";
import {
  AxisLock,
  createWorld2D,
  createWorld3D,
  PhysicsWorld2D,
  sphere,
  circle,
  halfSpace3D,
  box2D,
  saveWorld,
  openWorld,
} from "@ningy/physics";
it("compiles local and group tuning at edit time and restores their inheritance and membership", () => {
  const w = createWorld2D({ gravity: [0, -10], timeStep: 0.1 });
  w.createBodyGroup("light", { gravityFactor: 0.25, maxLinearSpeed: 2 });
  const a = w.createBody({ group: "light" }),
    b = w.createBody({ group: "light", gravityFactor: 0.5 });
  w.step();
  expect(w.getBody(a).velocity[1]).toBeCloseTo(-0.25);
  expect(w.getBody(b).velocity[1]).toBeCloseTo(-0.5);
  w.configureBodyGroup("light", { gravityFactor: 1 });
  w.resetBodyParameters(b, "gravityFactor");
  w.step();
  expect(w.getBody(b).velocity[1]).toBeCloseTo(-1.5);
  const next = openWorld(saveWorld(w));
  if (!(next instanceof PhysicsWorld2D)) throw Error("dimension");
  next.configureBodyGroup("light", { maxLinearSpeed: 0.25 });
  expect(next.getBody(next.bodyAt(a.index)).velocity[1]).toBeCloseTo(-0.25);
  expect(w.getBody(a).velocity[1]).toBeCloseTo(-1.25);
  expect(() => w.configureBodyGroup("light", { gravityFactor: 3, linearLock: 8 })).toThrow();
  expect(w.getBodyParameters(a).gravityFactor).toBe(1);
  w.setBodyGroup(b);
  expect(w.getBodyParameters(b).maxLinearSpeed).toBe(-1);
  w.destroyBody(a);
  const c = w.createBody({});
  expect(w.getBodyParameters(c).maxLinearSpeed).toBe(-1);
});
it("locks directions in force integration, impulsive contact and frame constraints", () => {
  const w = createWorld2D({ gravity: [-8, -2], timeStep: 0.1 });
  w.createBody({ type: "static", shape: box2D([0.1, 1]) });
  const b = w.createBody({
    shape: circle(0.3),
    position: [0.4, 2],
    linearLock: AxisLock.x,
    angularLock: AxisLock.z,
    maxLinearSpeed: 2,
  });
  w.applyImpulse(b, [20, 8], [0, 0.3]);
  w.applyTorque(b, 30);
  expect(w.getBody(b).velocity).toEqual([0, 2]);
  for (let i = 0; i < 40; i++) w.step();
  expect(w.getBody(b).position[0]).toBe(0.4);
  expect(w.getBody(b).angularVelocity).toBe(0);
  const g = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.1, ccdMode: "sweep" });
  const locked = g.createBody({ shape: sphere(0.3), linearLock: AxisLock.x });
  const mover = g.createBody({
    position: [-2, 0, 0],
    velocity: [40, 0, 0],
    shape: sphere(0.3),
    collider: { restitution: 1 },
  });
  g.step();
  expect(g.getBody(locked).position[0]).toBe(0);
  expect(g.getBody(mover).velocity[0]).toBeCloseTo(-40, 8);
});
it("inverts the unconstrained inertia submatrix and honors sleep and velocity overrides", () => {
  const w = createWorld3D({
    gravity: [0, 0, 0],
    timeStep: 0.01,
    linearSleepThreshold: 0.1,
    sleepDelay: 1,
  });
  const b = w.createBody({
    mass: 1,
    inertia: [2, 3, 3, 0.5, 0.1, 0.4],
    angularLock: AxisLock.x | AxisLock.z,
    maxAngularSpeed: 1,
  });
  w.applyAngularImpulse(b, [90, 1.5, 90]);
  expect(w.getBody(b).angularVelocity[0]).toBe(0);
  expect(w.getBody(b).angularVelocity[1]).toBeCloseTo(0.5, 12);
  expect(w.getBody(b).angularVelocity[2]).toBe(0);
  w.applyAngularImpulse(b, [0, 60, 0]);
  expect(w.getBody(b).angularVelocity[1]).toBe(1);
  const sleeper = w.createBody({
    position: [3, 0, 0],
    velocity: [0.05, 0, 0],
    linearSleepThreshold: 0.08,
    sleepDelay: 0.02,
  });
  w.step();
  w.step();
  expect(w.isBodySleeping(sleeper)).toBe(true);
  const plane = w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const c = w.createBody({
    shape: sphere(0.5),
    position: [0, 0.5, 0],
    solverIterationOverride: 20,
  });
  w.applyForce(c, [0, -3, 0]);
  w.step();
  expect(w.getContacts().some((p) => p.a === plane || p.b === plane)).toBe(true);
  expect(w.solverStatistics.velocityIterations).toBeGreaterThan(0);
});

it("gives constrained contact rows a local iteration budget", () => {
  function sample(n: number) {
    const w = createWorld3D({
      gravity: [0, -10, 0],
      timeStep: 0.01,
      substeps: 1,
      solver: { velocityIterations: 1, positionIterations: 1, warmStarting: false },
    });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    for (let j = 0; j < 5; j++)
      w.createBody({ position: [0, 0.5 + j, 0], shape: sphere(0.5), solverIterationOverride: n });
    w.step();
    return w.solverStatistics;
  }
  const slow = sample(1),
    tight = sample(24);
  expect(tight.velocityIterations).toBe(24);
  expect(tight.residual).toBeLessThan(slow.residual);
});
