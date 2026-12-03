import { it, expect } from "vitest";
import { Fluid2D, Fluid3D, SmoothingKernel2D, type KernelKind } from "../src/index.js";
import { ParticleSystem2D, ParticleSystem3D } from "@ningy/physics-particles";
const kernels: KernelKind[] = ["poly6", "wendland-c2", "cubic-spline"];
it.each(kernels)(
  "integrates the normalized %s disk and differentiates the half-plane cap",
  (kind) => {
    const h = 0.7,
      k = new SmoothingKernel2D(kind, h),
      n = 4000,
      dr = h / n,
      c = new Float64Array(2),
      minus = new Float64Array(2),
      plus = new Float64Array(2);
    let total = 0;
    for (let i = 0; i < n; i++) {
      const r = (i + 0.5) * dr;
      total += 2 * Math.PI * r * k.value(r * r) * dr;
    }
    expect(total).toBeCloseTo(1, 6);
    k.writeWallCap(0, c);
    expect(c[0]).toBeCloseTo(0.5, 12);
    const d = 0.16,
      eps = 1e-5;
    k.writeWallCap(d, c);
    k.writeWallCap(d - eps, minus);
    k.writeWallCap(d + eps, plus);
    expect((plus[0]! - minus[0]!) / (2 * eps)).toBeCloseTo(c[1]!, 5);
    k.writeWallCap(-d, minus);
    expect(minus[0]! + c[0]!).toBeCloseTo(1, 12);
    if (kind === "poly6") {
      const expected = -(128 / (35 * Math.PI * h)) * (1 - (d / h) ** 2) ** 3.5;
      expect(c[1]).toBeCloseTo(expected, 4);
    }
  },
);
it("caps symmetric neighbors, retains isolated densities and changes kernels live", () => {
  const p = new ParticleSystem2D({ gravity: [0, 0] });
  for (const x of [0, 0.1, 0.4]) p.create({ position: [x, 0] });
  const f = new Fluid2D(p, { smoothingRadius: 1, maximumNeighbors: 1, kernel: "poly6" }),
    w = 4 / Math.PI;
  expect(f.densities()[2]).toBeCloseTo(w);
  expect(f.densities()[0]).toBe(f.densities()[1]);
  f.configuration.update({
    maximumNeighbors: 0,
    neighborSearchRadius: 0.05,
    kernel: "wendland-c2",
  });
  expect([...f.densities()]).toEqual(Array(3).fill(7 / Math.PI));
});
it("balances cohesion and vorticity confinement separately on each planar fluid component", () => {
  const p = new ParticleSystem2D({ gravity: [0, 0] });
  for (const offset of [0, 4])
    for (const [x, y, v] of [
      [0, 0, 0],
      [0.2, 0, 2],
      [0, 0.24, -1],
      [0.17, 0.21, 0.2],
    ] as const)
      p.create({ position: [offset + x, y], velocity: [-y, v] });
  const water = new Fluid2D(p, {
    smoothingRadius: 0.6,
    restDensity: 1000,
    viscosity: 0,
    vorticityStrength: 2,
  });
  expect(Math.max(...water.vorticity())).toBeGreaterThan(0.1);
  water.forces();
  const f = p.data.fields;
  for (const off of [0, 4]) {
    expect(Math.max(...f.fx.slice(off, off + 4).map(Math.abs))).toBeGreaterThan(0.01);
    expect(Array.from(f.fx.slice(off, off + 4)).reduce((a, b) => a + b, 0)).toBeCloseTo(0, 12);
    expect(Array.from(f.fy.slice(off, off + 4)).reduce((a, b) => a + b, 0)).toBeCloseTo(0, 12);
  }
  water.configuration.update({ vorticityStrength: 0, surfaceTension: 12 });
  f.fx.fill(0);
  f.fy.fill(0);
  water.forces();
  expect(f.fx[0]).toBeGreaterThan(0);
  expect(f.fy[0]).toBeGreaterThan(0);
  expect(Array.from(f.fx.slice(0, 4)).reduce((a, b) => a + b, 0)).toBeCloseTo(0, 12);
});
it("uses moving-wall density and inherited friction, and can restore the older cubic-only settings", () => {
  const p = new ParticleSystem2D({ gravity: [0, 0], radius: 0.05 }),
    id = p.create({ position: [0, 0], velocity: [1, -1] });
  const water = new Fluid2D(p, {
    restDensity: 100,
    smoothingRadius: 0.4,
    pressureStiffness: 0,
    viscosity: 0,
    boundaryFriction: 1,
  });
  const solo = water.densities()[0]!;
  water.boundaries.replace([{ normal: [0, 1], offset: 0, velocity: [0, 0.15] }]);
  expect(water.densities()[0]).toBeCloseTo(solo + 50, 8);
  p.step(0.02);
  expect(p.state(id).position[1]).toBeCloseTo(0.053, 10);
  expect(p.state(id).velocity[0]).toBeCloseTo(0);
  expect(p.state(id).velocity[1]).toBeCloseTo(0.15);
  const next = new ParticleSystem2D(),
    restored = Fluid2D.fromSnapshot(next, water.capture());
  expect(restored.boundaries.capture()).toEqual(water.boundaries.capture());
  const old = Fluid2D.fromSnapshot(next, {
    version: 1,
    scope: "system",
    overrides: { smoothingRadius: 0.3 },
  });
  expect(old.configuration.get("kernel")).toBe("cubic-spline");
  const count = next.stagesOf("planar-fluid").length;
  expect(() =>
    Fluid2D.fromSnapshot(next, {
      version: 2,
      configuration: { version: 1, scope: "system", overrides: {} },
      boundaries: [{ normal: [0, 0] }],
    }),
  ).toThrow();
  expect(next.stagesOf("planar-fluid").length).toBe(count);
  const p3 = new ParticleSystem3D(),
    f3 = new Fluid3D(p3);
  f3.boundaries.replace([{ normal: [0, 1, 0], offset: 0 }]);
  const state = f3.boundaries.capture();
  f3.boundaries.restore(state);
  expect(f3.boundaries.capture()).toEqual(state);
});
