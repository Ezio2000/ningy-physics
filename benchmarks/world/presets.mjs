import { createWorld3D, box3D, halfSpace3D, sampleWorld } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkPresets() {
  const names = createWorld3D().configuration.presetNames();
  return names.map((name) => {
    const w = createWorld3D({ sleepingEnabled: false });
    w.applyPreset(name);
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    for (let j = 0; j < 6; j++)
      for (let i = 0; i < 4; i++)
        w.createBody({ shape: box3D([0.4, 0.4, 0.4]), position: [j * 1.6, 0.4 + 0.8 * i, 0] });
    for (let i = 0; i < 90; i++) w.step();
    const r = measure("preset." + name, { bodies: 25, levels: 4 }, () => w.step());
    const m = sampleWorld(w);
    return {
      ...r,
      contacts: m.contacts,
      penetration: m.maxPenetration,
      residual: m.solver.residual,
      dt: w.configuration.resolve().timeStep,
      substeps: w.configuration.resolve().substeps,
    };
  });
}
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href)
  console.log(JSON.stringify({ environment: environment(), cases: benchmarkPresets() }, null, 2));
