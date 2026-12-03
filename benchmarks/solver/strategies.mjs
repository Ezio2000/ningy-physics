import { createWorld3D, box3D, halfSpace3D, sampleWorld } from "@ningy/physics";
import { measure, environment } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkSolvers() {
  return ["pgs", "jacobi", "tgs"].map((solverStrategy) => {
    const w = createWorld3D({
      timeStep: 1 / 120,
      sleepingEnabled: false,
      solver: {
        solverStrategy,
        velocityIterations: 16,
        temporalSubsteps: 4,
        temporalIterations: 2,
      },
    });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    for (let j = 0; j < 6; j++)
      for (let i = 0; i < 6; i++)
        w.createBody({ shape: box3D([0.5, 0.5, 0.5]), position: [2 * j, 0.5 + i, 0] });
    for (let i = 0; i < 240; i++) w.step();
    const sample = measure("solver." + solverStrategy, { columns: 6, levels: 6, hz: 120 }, () =>
      w.step(),
    );
    const state = sampleWorld(w);
    return {
      ...sample,
      residual: state.solver.residual,
      penetration: state.maxPenetration,
      slices: state.solver.slices,
    };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify({ environment: environment(), cases: benchmarkSolvers() }, null, 2));
