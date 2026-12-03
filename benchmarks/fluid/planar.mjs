import { ParticleSystem2D, Fluid2D } from "@ningy/physics";
import { measure, environment } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkPlanarFluid(side = 16) {
  return ["sph", "pbf"].map((method) => {
    const p = new ParticleSystem2D({ mass: 0.01, radius: 0.04, gravity: [0, 0] });
    for (let i = 0; i < side * side; i++)
      p.create({ position: [(i % side) * 0.09, Math.floor(i / side) * 0.09] });
    const f = new Fluid2D(p, {
      method,
      smoothingRadius: 0.2,
      restDensity: 1.2,
      densityIterations: 4,
    });
    const r = measure("fluid2d." + method, { particles: p.size, hz: 120 }, () => p.step(1 / 120));
    return { ...r, maxDensity: Math.max(...f.densities()) };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify({ environment: environment(), cases: benchmarkPlanarFluid() }, null, 2),
  );
