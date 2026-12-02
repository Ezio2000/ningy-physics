import { environment } from "./sample.mjs";
import { benchmarkHandles } from "../../benchmarks/core/handles.mjs";
import { benchmarkLayout } from "../../benchmarks/memory/layouts.mjs";
import { benchmarkIntegration } from "../../benchmarks/math/integration.mjs";
import { benchmarkEcs } from "../../benchmarks/ecs/query.mjs";
import { benchmarkDynamics } from "../../benchmarks/dynamics/integrate.mjs";
import { benchmarkPrecision } from "../../benchmarks/dynamics/precision.mjs";
import { benchmarkCollision } from "../../benchmarks/collision/sweep.mjs";
import { benchmarkBroadPhases } from "../../benchmarks/collision/broad-phase.mjs";
import { benchmarkQueries } from "../../benchmarks/collision/queries.mjs";
import { benchmarkConvex } from "../../benchmarks/collision/convex.mjs";
import { benchmarkCcd } from "../../benchmarks/collision/ccd.mjs";
import { benchmarkSolver } from "../../benchmarks/solver/support.mjs";
import { benchmarkSolvers } from "../../benchmarks/solver/strategies.mjs";
import { benchmarkMaterials } from "../../benchmarks/solver/materials.mjs";
import {
  benchmarkConstraints,
  benchmarkEndpointRestore,
} from "../../benchmarks/constraints/custom.mjs";
import { benchmarkWorld } from "../../benchmarks/world/step.mjs";
import { benchmarkParticles } from "../../benchmarks/particles/integrate.mjs";
import { benchmarkFluid } from "../../benchmarks/fluid/step.mjs";
import { benchmarkPlanarFluid } from "../../benchmarks/fluid/planar.mjs";
import { benchmarkPlanarSheet } from "../../benchmarks/softbody/planar-sheet.mjs";
import { benchmarkVolumes } from "../../benchmarks/softbody/volume.mjs";
import { benchmarkArticulationContacts } from "../../benchmarks/articulation/contacts.mjs";
import { benchmarkPlanarMaterials } from "../../benchmarks/fluid/planar-material.mjs";
import { benchmarkShellMaterial } from "../../benchmarks/softbody/shell.mjs";
import { benchmarkArticulation } from "../../benchmarks/articulation/tree.mjs";
import { benchmarkPresets } from "../../benchmarks/world/presets.mjs";
import { benchmarkIslandSettings } from "../../benchmarks/world/island-policy.mjs";
import { benchmarkPipeline } from "../../benchmarks/world/pipeline.mjs";
import { benchmarkTelemetry } from "../../benchmarks/world/telemetry.mjs";
import { benchmarkBoxStacks } from "../../benchmarks/world/box-stack.mjs";
import { benchmarkPositions } from "../../benchmarks/compute/positions.mjs";
import { benchmarkWorkers } from "../../benchmarks/compute/workers.mjs";
import { computeCapabilities } from "@ningy/physics-compute";
const full = process.argv.includes("--full"),
  counts = full ? [1000, 10000, 100000, 1000000] : [1000, 10000],
  bodies = full ? [100, 1000, 10000, 100000] : [100, 1000],
  frequencies = full ? [60, 120, 240] : [60],
  results = [];
results.push(benchmarkHandles(), ...benchmarkIntegration());
for (const layout of ["aos", "soa", "aosoa"])
  for (const precision of ["f32", "f64"])
    results.push(benchmarkLayout(layout, precision, full ? 100000 : 10000));
for (const n of counts) {
  results.push(benchmarkEcs(n));
  for (const hz of frequencies) results.push(benchmarkParticles(n, hz));
}
for (const n of bodies) {
  for (const hz of frequencies) {
    for (const d of [2, 3]) results.push(benchmarkDynamics(d, n, hz));
    results.push(benchmarkWorld(n, hz));
  }
  results.push(benchmarkCollision(n));
}
results.push(
  benchmarkSolver(1000),
  benchmarkConstraints(),
  ...benchmarkEndpointRestore(full ? 10000 : 1000),
  benchmarkQueries(full ? 100 : 32),
  ...benchmarkBroadPhases(full ? 10000 : 1000),
  ...benchmarkConvex(),
  ...benchmarkCcd(),
  ...benchmarkPrecision(),
);
for (const method of ["sph", "pbf"]) results.push(benchmarkFluid(8, method));
results.push(
  ...benchmarkPlanarFluid(full ? 16 : 8),
  benchmarkPlanarSheet(full ? 24 : 8),
  ...benchmarkVolumes(full ? 128 : 16),
  ...benchmarkArticulation(full ? 256 : 32),
  benchmarkArticulationContacts(),
  ...benchmarkPlanarMaterials(full ? 16 : 8),
  ...benchmarkShellMaterial(full ? 12 : 6),
  benchmarkBoxStacks(full ? 40 : 4, 5),
  ...benchmarkSolvers(),
  ...benchmarkMaterials(),
  ...benchmarkPipeline(),
  ...benchmarkIslandSettings(full ? 256 : 32),
  ...benchmarkPresets(),
);
const cap = computeCapabilities();
for (const kind of [
  "javascript",
  ...(cap.wasm ? ["wasm"] : []),
  ...(cap.simd ? ["wasm-simd"] : []),
])
  results.push(benchmarkPositions(kind, full ? 100000 : 10000));
results.push(await benchmarkWorkers(full ? 100000 : 10000));
const { environment: host, cases, ...telemetry } = await benchmarkTelemetry();
results.push(...cases);
const unitsByName = {
  "particles.integrate": ["particles", "particles"],
  "ecs.query": ["entities", "entities"],
  "collision.sweep": ["spheres", "proxies"],
  "solver.support": ["contacts", "contacts"],
  "dynamics.integrate": ["bodies", "bodies"],
  "world.support": ["dynamicBodies", "bodies"],
};
for (const r of results) {
  const metric = unitsByName[r.name];
  if (metric)
    r.throughput = { unit: metric[1] + "/s", p50: (r.parameters[metric[0]] * 1000) / r.p50 };
}
console.log(
  JSON.stringify(
    {
      environment: host ?? environment(),
      units: "ms",
      suite: full ? "full" : "standard",
      results,
      telemetry,
    },
    null,
    2,
  ),
);
