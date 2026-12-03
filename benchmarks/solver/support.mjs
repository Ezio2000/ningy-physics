import { Bodies3D } from "@ningy/physics-dynamics";
import { ContactBatch } from "@ningy/physics-constraints";
import { Configuration } from "@ningy/physics-config";
import { solveContacts3D, solverParameters } from "@ningy/physics-solver";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkSolver(count) {
  const bodies = new Bodies3D(count + 1),
    batch = new ContactBatch(),
    s = new Configuration(solverParameters).resolve();
  bodies.add(0, { type: "static" });
  batch.begin();
  for (let i = 1; i <= count; i++) {
    bodies.add(i, { position: [i, 1, 0] });
    batch.touch(
      {
        a: i,
        b: 0,
        nx: 0,
        ny: -1,
        nz: 0,
        depth: 0,
        feature: 0,
        subshapeA: 0,
        subshapeB: 0,
        rax: 0,
        ray: -1,
        raz: 0,
        rbx: i,
        rby: 0,
        rbz: 0,
        friction: 0.5,
        restitution: 0,
        sensor: false,
      },
      bodies.index,
      bodies.data.fields,
    );
  }
  batch.end();
  return measure(
    "solver.support",
    { contacts: count, velocityIterations: s.velocityIterations },
    () => {
      bodies.integrateVelocities(1 / 60, [0, -9.81, 0]);
      solveContacts3D(bodies, batch, s);
    },
  );
}
