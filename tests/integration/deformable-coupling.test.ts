import { expect, it } from "vitest";
import {
  createWorld3D,
  ParticleSystem3D,
  SoftMesh,
  Fluid3D,
  connectParticles,
  connectSoftSurface,
  attachParticleToRigid,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
import { Vector3, rotateVector } from "@ningy/physics-math";
it("couples a fluid sample to the interior of a membrane, restores the binding and retires it when the sheet is removed", () => {
  const w = createWorld3D({ timeStep: 1 / 120, gravity: [0, 0, 0] }),
    soft = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    drops = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const sheet = SoftMesh.fromTriangles(soft, {
    name: "skin",
    positions: [
      [-1, 0, -1],
      [0, 0, 1],
      [1, 0, -1],
    ],
    triangles: [[0, 1, 2]],
    mass: 3,
  });
  new Fluid3D(drops, { viscosity: 0 });
  const id = drops.create({ position: [0, 0.03, 0], velocity: [0, -1, 0], radius: 0.05, mass: 1 });
  connectParticles(w, soft, { name: "soft" });
  connectParticles(w, drops, { name: "fluid" });
  connectSoftSurface(w, "interface", "soft", "skin", "fluid", { restitution: 0.5 });
  w.step();
  expect(drops.state(id).velocity[1]).toBeGreaterThan(-0.7);
  const total =
    drops.state(id).velocity[1] +
    Array.from(soft.data.fields.vy.subarray(0, 3)).reduce((a, b) => a + b, 0);
  expect(total).toBeCloseTo(-1, 11);
  const other = openWorld(saveWorld(w));
  if (!(other instanceof PhysicsWorld3D)) throw new Error("dimension");
  for (let i = 0; i < 30; i++) {
    w.step();
    other.step();
  }
  expect(saveWorld(w)).toEqual(saveWorld(other));
  sheet.dispose();
  expect(w.getExtension("interface")).toBeUndefined();
});
it("transfers off-center attachment motion to rigid spin with equal and opposite momentum", () => {
  const w = createWorld3D({ timeStep: 1 / 240, gravity: [0, 0, 0] }),
    b = w.createBody({ mass: 2, inertia: 1 }),
    p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    id = p.create({ position: [1, 0, 0], velocity: [0, 1, 0], mass: 1 });
  connectParticles(w, p, { name: "nodes" });
  attachParticleToRigid(w, "pin", "nodes", id, b, { localAnchor: [1, 0, 0], damping: 4 });
  for (let i = 0; i < 160; i++) w.step();
  const body = w.getBody(b),
    node = p.state(id);
  expect(
    Vector3.length(
      Vector3.subtract(
        node.position,
        Vector3.add(body.position, rotateVector(body.orientation, [1, 0, 0])),
      ),
    ),
  ).toBeLessThan(1e-6);
  expect(body.angularVelocity[2]).toBeGreaterThan(0.1);
  expect(Vector3.add(node.velocity, Vector3.scale(body.velocity, 2))).toEqual(
    [0, 1, 0].map((x) => expect.closeTo(x, 10)),
  );
  const other = openWorld(saveWorld(w));
  if (!(other instanceof PhysicsWorld3D)) throw new Error("dimension");
  for (let i = 0; i < 25; i++) {
    w.step();
    other.step();
  }
  expect(saveWorld(w)).toEqual(saveWorld(other));
  w.destroyBody(b);
  expect(w.getExtension("pin")).toBeUndefined();
});
it("can archive immediately after an attached particle expires within a substep", () => {
  const w = createWorld3D({ timeStep: 0.01 }),
    b = w.createBody({ type: "static" }),
    p = new ParticleSystem3D(),
    id = p.create({ position: [0, 0, 0], lifetime: 0.01 });
  connectParticles(w, p, { name: "nodes" });
  attachParticleToRigid(w, "pin", "nodes", id, b, { localAnchor: [0, 0, 0] });
  w.step();
  expect(w.getExtension("pin")).toBeUndefined();
  expect(() => saveWorld(w)).not.toThrow();
});
