import { expect, it } from "vitest";
import { Bodies2D, Bodies3D } from "@ningy/physics-dynamics";
it("integrates force and torque through planar mass and inertia", () => {
  const b = new Bodies2D(1),
    i = b.add(1, { mass: 2, inertia: 4 });
  b.applyForce(i, [0, 8], [2, 0]);
  b.integrateVelocities(0.5, [0, 0]);
  b.integratePositions(0.5);
  expect(b.state(i)).toEqual({ position: [0, 1], velocity: [0, 2], angle: 1, angularVelocity: 2 });
  b.clearForces();
  b.integrateVelocities(0.5, [0, 0]);
  expect(b.state(i).angularVelocity).toBe(2);
});
it("transfers spatial angular impulse and keeps kinematics independent of gravity", () => {
  const b = new Bodies3D(1),
    i = b.add(7, { mass: 2, inertia: 4 }),
    k = b.add(9, { type: "kinematic", velocity: [0, 0, 1] });
  b.applyImpulse(i, [0, 4, 0], [0, 0, 2]);
  expect(b.state(i).angularVelocity).toEqual([-2, 0, 0]);
  b.integrateVelocities(1, [0, -10, 0]);
  b.integratePositions(1);
  expect(b.state(k).position).toEqual([0, 0, 1]);
  b.remove(7);
  expect(b.row(9)).toBe(0);
  expect(b.state(0).velocity).toEqual([0, 0, 1]);
});
it("keeps invalid input atomic", () => {
  const b = new Bodies2D();
  expect(() => b.add(4, { mass: -1 })).toThrow();
  expect(b.size).toBe(0);
  const i = b.add(4);
  expect(() => b.configure(i, { gravityFactor: 0.5, linearDamping: -0.1 })).toThrow();
  expect(b.data.fields.gravityFactor[i]).toBe(1);
});
