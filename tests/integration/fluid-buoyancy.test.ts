import { expect, it } from "vitest";
import {
  Buoyancy,
  Fluid3D,
  ParticleSystem3D,
  createWorld3D,
  connectParticles,
  openWorld,
  saveWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
it("balances the weight of a neutrally buoyant body and sends the opposite impulse to free liquid", () => {
  const w = createWorld3D({ timeStep: 0.001, gravity: [0, -10, 0] }),
    p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    drop = p.create({ position: [0, 0, 0], mass: 1000 }),
    f = new Fluid3D(
      p,
      { restDensity: 1000, smoothingRadius: 1, pressureStiffness: 0, viscosity: 0 },
      "water",
    );
  const body = w.createBody({ mass: 2 });
  connectParticles(w, p, { name: "liquid" });
  const displaced = Buoyancy.create(w, "float", {
    body,
    particleGroup: "liquid",
    fluid: "water",
    samples: [{ localPoint: [0, 0, 0], volume: 0.002 }],
  });
  w.step();
  expect(displaced.displacedVolume).toBeCloseTo(0.002, 13);
  expect(displaced.force[1]).toBeCloseTo(20, 13);
  expect(w.getBody(body).velocity[1]).toBeCloseTo(0, 13);
  expect(p.state(drop).velocity[1] * 1000).toBeCloseTo(-0.02, 12);
  f.boundaries.replace([{ normal: [0, 1, 0], offset: -0.2, velocity: [0, 0.1, 0] }]);
  const archive = saveWorld(w),
    second = openWorld(archive);
  if (!(second instanceof PhysicsWorld3D)) throw new Error("dimension");
  for (let i = 0; i < 20; i++) {
    w.step();
    second.step();
  }
  expect(saveWorld(second)).toEqual(saveWorld(w));
  f.dispose();
  expect(w.getExtension("float")).toBeUndefined();
});
