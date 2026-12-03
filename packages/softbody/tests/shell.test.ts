import { expect, it } from "vitest";
import { SoftMesh, dihedral } from "@ningy/physics-softbody";
import { ParticleSystem3D } from "@ningy/physics-particles";
import { Vector3, wrapAngle } from "@ningy/physics-math";
const points: Vector3[] = [
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [0, -1, 0],
  ],
  triangles = [
    [0, 1, 2],
    [1, 0, 3],
  ] as const;
it("matches all twelve signed dihedral derivatives against independent finite differences", () => {
  const x: Vector3[] = [
      [0.1, 0.2, 0],
      [1.2, -0.1, 0.15],
      [0, 1, -0.1],
      [0.2, -0.6, 0.8],
    ],
    fn = (p: Vector3[]) => dihedral(p[0]!, p[1]!, p[2]!, p[3]!)!,
    f = fn(x),
    h = 1e-6;
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 3; j++) {
      const step = (s: number) =>
        x.map((v, k) =>
          k !== i ? v : (v.map((c, d) => c + (d === j ? s : 0)) as unknown as Vector3),
        );
      const fd = wrapAngle(fn(step(h)).angle - fn(step(-h)).angle) / (2 * h);
      expect(f.gradients[i]![j]).toBeCloseTo(fd, 7);
    }
});
it("flattens a hinged membrane while conserving the positions of its three pinned vertices", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0], damping: 3 }),
    mesh = SoftMesh.fromTriangles(p, {
      name: "sheet",
      positions: points,
      triangles,
      pinned: [0, 1, 2],
      bendingCompliance: 0,
      iterations: 5,
    });
  expect(p.stageResource("sheet")).toBe(mesh);
  p.data.fields.z[3] = 0.5;
  for (let i = 0; i < 150; i++) p.step(1 / 240);
  expect(Math.abs(p.state(mesh.vertices[3]!).position[2])).toBeLessThan(1e-6);
  for (let i = 0; i < 3; i++) expect(p.state(mesh.vertices[i]!).position).toEqual(points[i]);
  mesh.dispose();
  expect(p.stageResource("sheet")).toBeUndefined();
});
it("integrates pressure over triangle area and tears a membrane once its edge strain exceeds the material threshold", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    membrane = SoftMesh.fromTriangles(p, {
      positions: points.slice(0, 3),
      triangles: [[0, 1, 2]],
      mass: 3,
      settings: { pressure: 12 },
    });
  p.step(0.01);
  expect(p.data.fields.vz[0]! + p.data.fields.vz[1]! + p.data.fields.vz[2]!).toBeCloseTo(
    12 * 0.5 * 0.01,
    12,
  );
  membrane.configuration.update({ fractureEnabled: true, fractureStrain: 0.1 });
  p.data.fields.x[1] = 2;
  p.step(0.01);
  expect(membrane.surface.length).toBe(0);
  expect(membrane.constraintCount).toBeLessThan(3);
});
