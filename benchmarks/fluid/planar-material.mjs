import { ParticleSystem2D, Fluid2D } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkPlanarMaterials(side = 16) {
  return ["poly6", "wendland-c2", "cubic-spline"].map((kernel) => {
    const group = new ParticleSystem2D({ gravity: [0, -1], radius: 0.035, mass: 0.01 });
    for (let y = 0; y < side; y++)
      for (let x = 0; x < side; x++)
        group.create({
          position: [x * 0.09, 0.04 + y * 0.09],
          velocity: [(0.1 * y) / side, (-0.2 * x) / side],
        });
    const fluid = new Fluid2D(group, {
      kernel,
      method: "pbf",
      restDensity: 1.3,
      smoothingRadius: 0.2,
      densityIterations: 3,
      maximumNeighbors: 10,
      surfaceTension: 0.003,
      vorticityStrength: 0.3,
    });
    fluid.boundaries.replace([{ normal: [0, 1], offset: 0 }]);
    const r = measure(
      "fluid2d.surface",
      { kernel, particles: group.size, neighborCap: 10, hz: 120 },
      () => group.step(1 / 120),
    );
    return {
      ...r,
      maxDensity: Math.max(...fluid.densities()),
      minCenterY: Math.min(...group.data.fields.y.subarray(0, group.size)),
    };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify({ environment: environment(), cases: benchmarkPlanarMaterials() }, null, 2),
  );
