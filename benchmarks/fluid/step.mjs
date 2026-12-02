import { Fluid3D } from "@ningy/physics-fluid";
import { ParticleSystem3D } from "@ningy/physics-particles";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkFluid(side, method) {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  for (let z = 0; z < side; z++)
    for (let y = 0; y < side; y++)
      for (let x = 0; x < side; x++) p.create({ position: [x * 0.1, y * 0.1, z * 0.1] });
  new Fluid3D(p, { method, smoothingRadius: 0.18, restDensity: 1100, viscosity: 0.01 });
  return measure(
    "fluid.equilibrium",
    { method, particles: p.size, spacing: 0.1, restDensity: 1100, hz: 120 },
    () => p.step(1 / 120),
  );
}
