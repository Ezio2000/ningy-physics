import { expect, it } from "vitest";
import { ParticleSystem3D } from "@ningy/physics-particles";
import { Fluid3D } from "@ningy/physics-fluid";
it("matches the 3D poly6 density field including self and the support boundary", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  p.create({ position: [0, 0, 0], mass: 2 });
  p.create({ position: [0.5, 0, 0], mass: 3 });
  p.create({ position: [1, 0, 0], mass: 1 });
  const fluid = new Fluid3D(p, { smoothingRadius: 1 });
  const factor = 315 / (64 * Math.PI);
  expect(fluid.densities()[0]).toBeCloseTo(factor * (2 + 3 * 0.75 ** 3), 12);
});
it("conserves unequal-mass momentum under pressure and dissipates relative velocity through viscosity", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    a = p.create({ position: [0, 0, 0], velocity: [0, 1, 0], mass: 1 }),
    b = p.create({ position: [0.5, 0, 0], velocity: [0, -0.5, 0], mass: 2 });
  new Fluid3D(p, { smoothingRadius: 1, restDensity: 0.5, pressureStiffness: 10, viscosity: 1 });
  p.step(0.001);
  const va = p.state(a).velocity,
    vb = p.state(b).velocity;
  expect(va[0]).toBeLessThan(0);
  expect(vb[0]).toBeGreaterThan(0);
  expect(va[0] + 2 * vb[0]).toBeCloseTo(0, 13);
  expect(va[1] + 2 * vb[1]).toBeCloseTo(0, 13);
  expect(va[1] - vb[1]).toBeLessThan(1.5);
});
it("reduces compressive density error without displacing the center of mass", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const a = p.create({ position: [-0.15, 0, 0] }),
    b = p.create({ position: [0.15, 0, 0] });
  const fluid = new Fluid3D(p, {
    method: "pbf",
    restDensity: 2,
    smoothingRadius: 1,
    viscosity: 0,
    densityIterations: 8,
  });
  const before = fluid.densities()[0]! - 2;
  expect(before).toBeGreaterThan(0.5);
  p.step(0.01);
  const after = Math.max(0, fluid.densities()[0]! - 2);
  expect(after).toBeLessThan(before * 0.03);
  expect(p.state(a).position[0] + p.state(b).position[0]).toBeCloseTo(0, 13);
});
