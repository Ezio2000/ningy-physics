/**
 * Runs all benchmark suites and prints Markdown tables. Usage:
 *   pnpm benchmark            # all suites
 *   pnpm benchmark world ecs  # selected suites
 */
import os from "node:os";
import { collisionCases } from "../../benchmarks/collision/collision.bench.ts";
import { ecsCases } from "../../benchmarks/ecs/ecs.bench.ts";
import { worldCases } from "../../benchmarks/world/world.bench.ts";
import { world2Cases } from "../../benchmarks/world/world2.bench.ts";
import { particleCases } from "../../benchmarks/particles/particles.bench.ts";
import { stateCases } from "../../benchmarks/world/state.bench.ts";
import { computeCases } from "../../benchmarks/compute/fluid-backends.bench.ts";
import { type BenchmarkCase, formatResults, runCase } from "./harness.ts";

const suites: Record<string, () => BenchmarkCase[] | Promise<BenchmarkCase[]>> = {
  ecs: ecsCases,
  collision: collisionCases,
  world: worldCases,
  world2d: world2Cases,
  particles: particleCases,
  state: stateCases,
  compute: computeCases,
};

const selected = process.argv.slice(2);
const names = selected.length > 0 ? selected : Object.keys(suites);
console.log(
  `Node ${process.version}, ${os.cpus()[0]?.model ?? "unknown CPU"}, ${os.cpus().length} cores, ${os.platform()} ${os.arch()}`,
);
for (const name of names) {
  const suite = suites[name];
  if (suite === undefined) throw new Error(`Unknown suite "${name}"`);
  console.log(`\n### ${name}\n`);
  const cases = await suite();
  console.log(formatResults(cases.map((benchmark) => runCase(benchmark))));
}
// Worker-backed cases leave no threads behind after teardown; exit explicitly in case a host keeps any.
process.exit(0);
