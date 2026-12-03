import { TetrahedralBody } from "@ningy/physics-softbody";
import { ParticleSystem3D } from "@ningy/physics-particles";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkVolumes(count = 128) {
  return ["fem", "xpbd", "shape-matching"].map((method) => {
    const p = new ParticleSystem3D({ gravity: [0, 0, 0] });
    const points = [],
      cells = [];
    for (let i = 0; i < count; i++) {
      const start = points.length;
      points.push([2 * i, 0, 0], [2 * i + 1, 0, 0], [2 * i, 1, 0], [2 * i, 0, 1]);
      cells.push([start, start + 1, start + 2, start + 3]);
    }
    TetrahedralBody.create(p, {
      vertices: points,
      cells,
      density: 100,
      settings: { method, iterations: 4 },
    });
    for (let i = 1; i < points.length; i += 4) p.data.fields.vy[i] = 0.1;
    return measure("softbody." + method, { tetrahedra: count, iterations: 4, hz: 240 }, () =>
      p.step(1 / 240),
    );
  });
}
