import { expect, it } from "vitest";
import {
  createWorld3D,
  connectParticles,
  ParticleSystem3D,
  ParticleGroupContacts,
  SoftMesh,
  Fluid3D,
} from "@ningy/physics";
it("transfers fluid momentum to a free rope vertex on a shared world substep", () => {
  const fluidGroup = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    clothGroup = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const fluid = new Fluid3D(fluidGroup, { method: "pbf", smoothingRadius: 0.2, restDensity: 1000 });
  const water = fluidGroup.create({
    position: [0, 0.14, 0],
    velocity: [0, -2, 0],
    radius: 0.1,
    mass: 1,
  });
  const rope = SoftMesh.rope(clothGroup, {
    start: [0, 0, 0],
    end: [1, 0, 0],
    segments: 1,
    mass: 2,
    radius: 0.05,
    pinStart: false,
  });
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.01 });
  connectParticles(w, fluidGroup);
  connectParticles(w, clothGroup);
  const contact = new ParticleGroupContacts(fluidGroup, clothGroup);
  w.on("after-substep", () => contact.solve());
  w.step();
  const waterSpeed = fluidGroup.state(water).velocity[1],
    vertexSpeed = clothGroup.state(rope.vertices[0]!).velocity[1];
  expect(vertexSpeed).toBeLessThan(0);
  expect(waterSpeed + vertexSpeed).toBeCloseTo(-2, 12);
  expect(fluid.densities()[0]).toBeGreaterThan(0);
});
