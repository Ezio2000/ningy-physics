import { createWorld3D, createRagdoll, connectArticulation, halfSpace3D } from "@ningy/physics";
import { measure, environment } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkArticulationContacts() {
  const w = createWorld3D({ frequency: 120 }),
    r = createRagdoll();
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  connectArticulation(w, "ragdoll", r);
  for (let i = 0; i < 600; i++) w.step();
  return measure(
    "articulation.rigid-contact",
    { links: r.linkCount, degrees: r.degrees, hz: 120 },
    () => w.step(),
  );
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify(
      { environment: environment(), cases: [benchmarkArticulationContacts()] },
      null,
      2,
    ),
  );
