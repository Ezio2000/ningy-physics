import { ParticleSystem2D, SoftMesh2D } from "@ningy/physics";
import { measure } from "../../tools/benchmark/sample.mjs";

export function benchmarkPlanarSheet(side = 24) {
  const p = new ParticleSystem2D({ gravity: [0, -9.81] }),
    positions = [],
    triangles = [],
    fixed = [];
  for (let y = 0; y <= side; y++)
    for (let x = 0; x <= side; x++) {
      const i = positions.length;
      positions.push([x / side, -y / side]);
      if (!y) fixed.push(i);
      if (x && y) triangles.push([i - side - 2, i - side - 1, i], [i - side - 2, i, i - 1]);
    }
  SoftMesh2D.sheet(p, { positions, triangles, fixed, mass: 0.01, iterations: 4 });
  return measure(
    "softbody2d.membrane",
    { triangles: triangles.length, particles: p.size, iterations: 4, hz: 120 },
    () => p.step(1 / 120),
  );
}
