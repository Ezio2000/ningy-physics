import { expect, it } from "vitest";
import {
  createWorld3D,
  ParticleSystem3D,
  TetrahedralBody,
  connectParticles,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
it("archives evolving plastic material bases and continues the coupled tetrahedral world exactly", () => {
  const w = createWorld3D({ timeStep: 1 / 240 }),
    p = new ParticleSystem3D({ gravity: [0, -0.5, 0] });
  TetrahedralBody.create(p, {
    vertices: [
      [0, 0, 0],
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
    cells: [[0, 1, 2, 3]],
    pinned: [0],
    settings: { method: "fem", plasticRate: 0.8, yieldStrain: 0.02 },
  });
  p.data.fields.x[1] = 1.24;
  connectParticles(w, p, { name: "gel" });
  for (let i = 0; i < 40; i++) w.step();
  const archive = saveWorld(w),
    restored = openWorld(archive);
  if (!(restored instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(saveWorld(restored)).toEqual(archive);
  for (let i = 0; i < 100; i++) {
    w.step();
    restored.step();
  }
  expect(saveWorld(restored)).toEqual(saveWorld(w));
});
