import { ParticleSystem3D, SoftMesh } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkShellMaterial(side = 12) {
  return [false, true].map((bend) => {
    const p = new ParticleSystem3D({ gravity: [0, -1, 0] }),
      cloth = SoftMesh.cloth(p, {
        columns: side,
        rows: side,
        spacing: 0.1,
        origin: [0, 2, 0],
        pinTopCorners: true,
      });
    cloth.configuration.update({
      stretchCompliance: 1e-5,
      shearCompliance: 2e-5,
      bendingCompliance: bend ? 0.004 : "disabled",
      iterations: 4,
    });
    p.data.fields.vz[Math.floor(p.size / 2)] = 0.8;
    return measure(
      "shell.projection",
      { particles: p.size, bending: bend, hz: 120, iterations: 4 },
      () => p.step(1 / 120),
    );
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify({ environment: environment(), cases: benchmarkShellMaterial() }, null, 2),
  );
