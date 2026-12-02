import { expect, it } from "vitest";
import { Fluid3D, SmoothingKernel3D } from "@ningy/physics-fluid";
import { ParticleSystem3D } from "@ningy/physics-particles";
import { Vector3 } from "@ningy/physics-math";
it("normalizes all radial kernels and matches derivatives of density and missing wall volume", () => {
  for (const kind of ["poly6", "wendland-c2", "cubic-spline"] as const) {
    const kernel = new SmoothingKernel3D(kind, 1.3),
      n = 10000,
      h = 1.3 / n;
    let sum = 0;
    for (let i = 0; i < n; i++) {
      const r = h * (i + 0.5);
      sum += 4 * Math.PI * r * r * kernel.value(r * r) * h;
    }
    expect(sum).toBeCloseTo(1, 10);
    for (const r of [0.2, 0.5, 0.75, 1.1]) {
      const d = 1e-5,
        derivative = (kernel.value((r + d) ** 2) - kernel.value((r - d) ** 2)) / (2 * d);
      expect(derivative).toBeCloseTo(-r * kernel.gradientFactor(r * r), 7);
      expect(kernel.wall(r).derivative).toBeCloseTo(
        (kernel.wall(r + d).fraction - kernel.wall(r - d).fraction) / (2 * d),
        7,
      );
    }
    expect(kernel.wall(0).fraction).toBeCloseTo(0.5, 13);
    expect(kernel.wall(0.2).fraction + kernel.wall(-0.2).fraction).toBeCloseTo(1, 14);
    expect(kernel.wall(2).fraction).toBe(0);
  }
});
it("applies central capillary attraction with unequal masses and bounds both ends of a capped neighborhood", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    a = p.create({ position: [-0.15, 0, 0], mass: 1 }),
    b = p.create({ position: [0.15, 0, 0], mass: 2 });
  const f = new Fluid3D(p, {
    kernel: "wendland-c2",
    smoothingRadius: 1,
    restDensity: 3,
    pressureStiffness: 0,
    viscosity: 0,
    surfaceTension: 5,
  });
  p.step(0.005);
  expect(p.state(a).velocity[0]).toBeGreaterThan(0);
  expect(p.state(a).velocity[0] + 2 * p.state(b).velocity[0]).toBeCloseTo(0, 13);
  const k = new SmoothingKernel3D("wendland-c2", 1);
  p.create({ position: [0.8, 0, 0], mass: 1 });
  f.configuration.update({ maximumNeighbors: 1 });
  expect(f.densities()[2]).toBeCloseTo(k.value(0), 13);
  f.configuration.update({ neighborSearchRadius: 0.05 });
  expect(f.densities()[0]).toBeCloseTo(k.value(0), 13);
});
it("recovers rigid rotation curl and applies confinement without bulk translation", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    rho = 10,
    spacing = 0.15,
    h = 0.45;
  let center = 0;
  for (let i = -4; i <= 4; i++)
    for (let j = -4; j <= 4; j++)
      for (let k = -4; k <= 4; k++) {
        const x = i * spacing,
          y = j * spacing,
          z = k * spacing;
        if (i === 0 && j === 0 && k === 0) center = p.size;
        p.create({ position: [x, y, z], velocity: [-y, x, 0], mass: rho * spacing ** 3 });
      }
  const f = new Fluid3D(p, {
    kernel: "cubic-spline",
    smoothingRadius: h,
    restDensity: rho,
    viscosity: 0,
    pressureStiffness: 0,
    vorticityStrength: 3,
  });
  const curl = f.vorticity()[center]!;
  expect(curl[0]).toBeCloseTo(0, 10);
  expect(curl[1]).toBeCloseTo(0, 10);
  expect(curl[2]).toBeGreaterThan(1.85);
  expect(curl[2]).toBeLessThan(2.18);
  const before = p.data.fields.vx.slice(0, p.size);
  p.step(0.002);
  let momentum: Vector3 = [0, 0, 0],
    energyChange = 0;
  for (let i = 0; i < p.size; i++) {
    const d = p.data.fields;
    momentum = Vector3.add(momentum, Vector3.scale([d.vx[i]!, d.vy[i]!, d.vz[i]!], d.mass[i]!));
    energyChange += Math.abs(before[i]! - d.vx[i]!);
  }
  expect(Vector3.length(momentum)).toBeLessThan(1e-10);
  expect(energyChange).toBeGreaterThan(0.001);
});
it("adds analytic density from a wall and enforces boundary motion, restitution and friction", () => {
  for (const method of ["sph", "pbf"] as const) {
    const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
      id = p.create({ position: [0, 0, 0], velocity: [1, -2, 0], mass: 0.001, radius: 0.05 }),
      f = new Fluid3D(p, {
        method,
        smoothingRadius: 1,
        restDensity: 1000,
        viscosity: 0,
        pressureStiffness: 0,
      });
    f.boundaries.replace([
      { normal: [0, 1, 0], offset: 0, velocity: [0, 0.2, 0], friction: 0.5, restitution: 0.5 },
    ]);
    expect(f.densities()[0]).toBeCloseTo(500 + (0.001 * 315) / (64 * Math.PI), 9);
    p.step(0.01);
    expect(p.state(id).position[1]).toBeCloseTo(0.052, 12);
    expect(p.state(id).velocity[1]).toBeCloseTo(1.3, 12);
    expect(p.state(id).velocity[0]).toBeCloseTo(0, 12);
  }
});
