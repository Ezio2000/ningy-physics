import { expect, it } from "vitest";
import { createWorld2D } from "@ningy/physics/d2";
import {
  createWorld3D,
  ParticleSystem3D,
  Fluid3D,
  SoftMesh,
  connectParticles,
  createRagdoll,
  connectArticulation,
} from "@ningy/physics/d3";
import * as physics from "@ningy/physics";
it("exposes working ESM entry points with shared factory identities", () => {
  expect(createWorld2D).toBe(physics.createWorld2D);
  expect(createWorld3D).toBe(physics.createWorld3D);
  expect(createWorld2D().bodyCount).toBe(0);
  expect(createWorld3D().bodyCount).toBe(0);
});

it("runs the spatial material and articulation domains from the standalone 3D entry", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const rope = SoftMesh.rope(p, { start: [0, 0, 0], end: [1, 0, 0], segments: 2 });
  new Fluid3D(p, { restDensity: 5000 });
  connectParticles(w, p, { name: "material" });
  connectArticulation(w, "rig", createRagdoll());
  w.step();
  expect(rope.vertices.length).toBe(3);
  expect(w.restart().getExtension("rig")?.kind).toBe("articulation");
});
