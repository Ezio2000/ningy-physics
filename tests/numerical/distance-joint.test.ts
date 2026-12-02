import { expect, it } from "vitest";
import { createWorld2D, createWorld3D } from "@ningy/physics";
it("supports a hanging mass at the analytical compliant spring extension", () => {
  const w = createWorld2D({ timeStep: 1 / 120, gravity: [0, -10] });
  const a = w.createBody({ type: "static" }),
    b = w.createBody({ position: [0, -1], mass: 2 });
  const joint = w.createDistanceJoint({ bodyA: a, bodyB: b, compliance: 0.01, damping: 8 });
  for (let i = 0; i < 2400; i++) w.step();
  expect(w.getBody(b).position[1]).toBeCloseTo(-1.2, 5);
  expect(w.jointForce(joint)).toBeCloseTo(20, 4);
  w.destroyBody(b);
  expect(w.hasJoint(joint)).toBe(false);
  expect(w.jointCount).toBe(0);
});
it("keeps both endpoints' center of mass and breaks an overloaded distance joint", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.01 }),
    a = w.createBody({ mass: 1 }),
    b = w.createBody({ mass: 3, position: [2, 0, 0] });
  const j = w.createDistanceJoint({ bodyA: a, bodyB: b, length: 1 });
  w.step();
  expect(w.getBody(b).position[0] - w.getBody(a).position[0]).toBeCloseTo(1);
  expect(w.getBody(a).position[0] + 3 * w.getBody(b).position[0]).toBeCloseTo(6);
  w.configureJoint(j, { breakForce: 0.01 });
  w.applyImpulse(b, [1, 0, 0]);
  w.step();
  expect(w.hasJoint(j)).toBe(false);
});
