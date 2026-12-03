import { Articulation } from "@ningy/physics-articulation";
import { MassProperties3D } from "@ningy/physics-dynamics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkArticulation(count) {
  const properties = { ...MassProperties3D.capsule(0.04, 0.12, 1), center: [0, -0.12, 0] };
  const entries = Array.from({ length: count }, (_, i) => ({
    name: "link-" + i,
    parent: i - 1,
    joint: { kind: "revolute", axis: i % 2 ? [0, 0, 1] : [1, 0, 0] },
    frame: { position: [0, -0.24, 0], orientation: [0, 0, 0, 1] },
    properties,
  }));
  const chain = new Articulation(entries),
    out = new Float64Array(count);
  chain.positions.set(out.map((_, i) => Math.sin(i) * 0.2));
  chain.velocities.set(out.map((_, i) => Math.cos(i) * 0.2));
  const env = { gravity: [0, -9.81, 0] };
  return [
    measure("articulation.forward", { links: count }, () => chain.forwardDynamics(env, out)),
    measure("articulation.inverse", { links: count }, () =>
      chain.inverseDynamics(chain.velocities, env, out),
    ),
  ];
}
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href)
  console.log(
    JSON.stringify(
      { environment: environment(), cases: [16, 64, 256].flatMap(benchmarkArticulation) },
      null,
      2,
    ),
  );
