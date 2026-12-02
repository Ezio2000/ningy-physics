import { expect, it } from "vitest";
import {
  box2D,
  box3D,
  createWorld2D,
  createWorld3D,
  halfSpace2D,
  halfSpace3D,
  circle,
  sphere,
  connectParticles,
  ParticleSystem3D,
  sampleWorld,
} from "@ningy/physics";
it("keeps five boxes supported by persistent multi-point manifolds in both dimensions", () => {
  const flat = createWorld2D({ timeStep: 1 / 120, substeps: 2, sleepingEnabled: false }),
    space = createWorld3D({ timeStep: 1 / 120, substeps: 2, sleepingEnabled: false });
  flat.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
  space.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const a = Array.from({ length: 5 }, (_, i) =>
      flat.createBody({ shape: box2D([0.6, 0.5]), position: [0, 0.5 + i] }),
    ),
    b = Array.from({ length: 5 }, (_, i) =>
      space.createBody({ shape: box3D([0.6, 0.5, 0.45]), position: [0, 0.5 + i, 0] }),
    );
  for (let i = 0; i < 1200; i++) {
    flat.step();
    space.step();
  }
  expect(flat.contactCount).toBe(10);
  expect(space.contactCount).toBe(20);
  a.forEach((id, i) => expect(flat.getBody(id).position[1]).toBeCloseTo(0.5 + i, 1));
  b.forEach((id, i) => {
    const [x, y, z] = space.getBody(id).position;
    expect(y).toBeCloseTo(0.5 + i, 1);
    expect(Math.hypot(x, z)).toBeLessThan(0.015);
  });
  expect(sampleWorld(space).maxPenetration).toBeLessThan(0.003);
});
it("sweeps a box through a thin obstacle and handles a rotating bar with stationary centers", () => {
  const flat = createWorld2D({
    gravity: [0, 0],
    timeStep: 0.1,
    ccdMode: "sweep",
    solver: { velocityIterations: 32 },
  });
  flat.createBody({ type: "static", shape: box2D([0.05, 4]) });
  const moving = flat.createBody({
    shape: box2D([0.2, 0.4]),
    position: [-5, 0],
    velocity: [100, 0],
    collider: { restitution: 1 },
  });
  flat.step();
  expect(flat.getBody(moving).position[0]).toBeCloseTo(-5.5, 5);
  expect(flat.toiEvents).toBe(1);
  const space = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.1, ccdMode: "sweep" });
  space.createBody({
    type: "kinematic",
    shape: box3D([2, 0.04, 0.1]),
    angularVelocity: [0, 0, Math.PI * 10],
  });
  const ball = space.createBody({ shape: sphere(0.12), position: [0, 1.5, 0] });
  space.step();
  expect(space.toiEvents).toBeGreaterThan(0);
  expect(space.ccdClampedTime).toBe(0);
  expect(space.getBody(ball).velocity[0]).toBeLessThan(-20);
});
it("rejects a sweep passing outside a thin box and reports an exhausted advancement budget", () => {
  const w = createWorld2D({ gravity: [0, 0], timeStep: 0.1, ccdMode: "sweep" });
  w.createBody({ type: "static", shape: box2D([2, 0.05]) });
  const id = w.createBody({ shape: circle(0.1), position: [-3, 0.16], velocity: [60, 0] });
  w.step();
  expect(w.toiEvents).toBe(0);
  expect(w.getBody(id).position[0]).toBeCloseTo(3);
  const limited = createWorld2D({
    gravity: [0, 0],
    timeStep: 0.1,
    ccdMode: "sweep",
    toiIterations: 1,
  });
  limited.createBody({ type: "static", shape: box2D([0.1, 1]) });
  limited.createBody({ shape: circle(0.1), position: [-2, 0], velocity: [50, 0] });
  limited.step();
  expect(limited.ccdClampedTime).toBeGreaterThan(0);
});
it("applies an eccentric particle impulse to the actual box face", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.01 }),
    p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const body = w.createBody({ mass: 2, shape: box3D([1, 0.2, 0.4]) });
  const particle = p.create({ position: [0.8, 0.25, 0], velocity: [0, -2, 0], radius: 0.05 });
  connectParticles(w, p, { friction: 0 });
  w.step();
  const rigid = w.getBody(body),
    fluid = p.state(particle);
  expect(rigid.angularVelocity[2]).toBeLessThan(0);
  expect(2 * rigid.velocity[1] + fluid.velocity[1]).toBeCloseTo(-2, 12);
});
