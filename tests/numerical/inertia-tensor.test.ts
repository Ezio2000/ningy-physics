import { expect, it } from "vitest";
import { createWorld3D, createWorld2D, sampleWorld } from "@ningy/physics";
import { Symmetric3 } from "@ningy/physics-math";
it("applies torque and off-center impulses through the rotated inverse tensor", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 1 / 100 }),
    q = Math.SQRT1_2;
  const b = w.createBody({ inertia: [2, 3, 4, 0, 0, 0], orientation: [0, 0, q, q] });
  const inv = w.getMassProperties(b).inverseInertia;
  expect(Symmetric3.apply(inv, [1, 0, 0])[0]).toBeCloseTo(1 / 3, 13);
  w.applyImpulse(b, [0, 0, 3], [0, 1, 0]);
  expect(w.getBody(b).angularVelocity[0]).toBeCloseTo(1, 13);
  w.applyTorque(b, [0, 10, 0]);
  w.step();
  const L = w.getAngularMomentum(b);
  expect(L[0]).toBeCloseTo(3, 12);
  expect(L[1]).toBeCloseTo(0.1, 12);
  expect(() => w.createBody({ inertia: [1, 1, 9, 0, 0, 0] })).toThrow();
  expect(w.bodyCount).toBe(1);
});
it("keeps spatial angular momentum and bounded kinetic energy in free tumbling", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 1 / 240 }),
    b = w.createBody({ inertia: [2, 3, 4, 0.2, -0.3, 0.6], angularVelocity: [1, 3, -2] });
  const initial = w.getAngularMomentum(b),
    energy = sampleWorld(w).kineticEnergy;
  let maxDrift = 0;
  for (let i = 0; i < 24000; i++) {
    w.step();
    if (i % 60 === 0)
      maxDrift = Math.max(maxDrift, Math.abs(sampleWorld(w).kineticEnergy - energy));
  }
  w.getAngularMomentum(b).forEach((v, i) => expect(Math.abs(v - initial[i]!)).toBeLessThan(2e-8));
  expect(maxDrift / energy).toBeLessThan(5e-6);
  expect(w.getBody(b).angularVelocity[0]).not.toBeCloseTo(1, 1);
});
it("reports planar orbital and spin angular momentum about the origin", () => {
  const w = createWorld2D({ gravity: [0, 0] }),
    b = w.createBody({ mass: 3, inertia: 2, position: [2, 0], velocity: [0, 4] });
  w.applyAngularImpulse(b, 3);
  expect(sampleWorld(w).angularMomentum).toBe(27);
});
