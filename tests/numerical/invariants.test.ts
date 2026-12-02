import { expect, it } from "vitest";
import { createWorld2D, createWorld3D, circle, sphere } from "@ningy/physics";
it.each([60, 120, 240])("matches the semi-implicit free-fall solution at %i Hz", (hz) => {
  const dt = 1 / hz,
    g = -9.81,
    w = createWorld3D({ timeStep: dt }),
    b = w.createBody({ position: [0, 10, 0] });
  for (let i = 0; i < hz; i++) w.step();
  const s = w.getBody(b);
  expect(s.velocity[1]).toBeCloseTo(g, 11);
  expect(s.position[1]).toBeCloseTo(10 + 0.5 * g * dt * dt * hz * (hz + 1), 11);
  expect(Math.abs(s.position[1] - (10 + g / 2))).toBeCloseTo((Math.abs(g) * dt) / 2, 11);
});
it.each([0, 0.5, 1])("preserves linear momentum and the requested restitution %f", (e) => {
  const w = createWorld2D({
      gravity: [0, 0],
      timeStep: 1 / 120,
      solver: { restitutionThreshold: 0 },
    }),
    shape = circle(0.5);
  const a = w.createBody({
    mass: 1,
    position: [-1, 0],
    velocity: [4, 0],
    shape,
    collider: { restitution: e },
  });
  const b = w.createBody({ mass: 3, position: [1, 0], shape, collider: { restitution: e } });
  for (let i = 0; i < 60; i++) w.step();
  const va = w.getBody(a).velocity[0],
    vb = w.getBody(b).velocity[0];
  expect(va + 3 * vb).toBeCloseTo(4, 12);
  expect(vb - va).toBeCloseTo(e * 4, 12);
  expect(0.5 * va * va + 1.5 * vb * vb).toBeCloseTo(8 - 6 * (1 - e * e), 12);
});
it("applies force throughout a tick and consumes it once with any substep count", () => {
  for (const substeps of [1, 2, 8]) {
    const w = createWorld3D({ gravity: [0, 0, 0], substeps, timeStep: 0.5 });
    const b = w.createBody({ mass: 2, shape: sphere(1) });
    w.applyForce(b, [0, 8, 0], [0, 0, 1]);
    w.step();
    w.step();
    const s = w.getBody(b);
    expect(s.velocity[1]).toBeCloseTo(2, 12);
    expect(s.angularVelocity[0]).toBeCloseTo(-5, 12);
    expect(Math.hypot(...s.orientation)).toBeCloseTo(1, 13);
  }
});
