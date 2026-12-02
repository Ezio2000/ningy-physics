import { environment } from "./sample.mjs";
import { benchmarkEcs } from "../../benchmarks/ecs/query.mjs";
import { benchmarkDynamics } from "../../benchmarks/dynamics/integrate.mjs";
import { benchmarkCollision } from "../../benchmarks/collision/sweep.mjs";
import { benchmarkSolver } from "../../benchmarks/solver/support.mjs";
import { benchmarkWorld } from "../../benchmarks/world/step.mjs";
import { benchmarkParticles } from "../../benchmarks/particles/integrate.mjs";
import { benchmarkFluid } from "../../benchmarks/fluid/step.mjs";
const full = process.argv.includes("--full");
const counts = full ? [1000, 10000, 100000, 1000000] : [1000, 10000];
const results = counts.map(benchmarkEcs);
for (const n of counts)
  for (const hz of full ? [60, 120, 240] : [60]) results.push(benchmarkParticles(n, hz));
for (const method of ["sph", "pbf"]) results.push(benchmarkFluid(8, method));
for (const n of full ? [100, 1000, 10000, 100000] : [100, 1000]) {
  for (const d of [2, 3]) results.push(benchmarkDynamics(d, n));
  results.push(benchmarkCollision(n));
}
results.push(benchmarkSolver(1000));
for (const n of full ? [100, 1000, 10000, 100000] : [100, 1000]) {
  for (const hz of full ? [60, 120, 240] : [60]) results.push(benchmarkWorld(n, hz));
}
for (const preset of ["mobile", "high-precision"]) results.push(benchmarkWorld(1000, 60, preset));
console.log(JSON.stringify({ environment: environment(), units: "ms", results }, null, 2));
