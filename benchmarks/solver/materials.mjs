import { createWorld3D, sphere, halfSpace3D } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkMaterials() {
  return ["scalar", "shared", "directional"].map((kind) => {
    const w = createWorld3D({ timeStep: 1 / 120, sleepingEnabled: false });
    const material =
      kind === "scalar"
        ? undefined
        : w.createMaterial(
            kind === "shared"
              ? {}
              : {
                  anisotropicFriction: [0.3, 1, 1],
                  staticFriction: 0.6,
                  dynamicFriction: 0.3,
                  rollingFriction: 0.02,
                  spinningFriction: 0.03,
                },
          );
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]), collider: { material } });
    for (let i = 0; i < 100; i++)
      w.createBody({
        mass: 1,
        shape: sphere(0.25),
        position: [i, 0.25, 0],
        velocity: [0.5, 0, 0],
        collider: { material },
      });
    return measure("material." + kind, { bodies: 100, hz: 120 }, () => w.step());
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify({ environment: environment(), cases: benchmarkMaterials() }, null, 2));
