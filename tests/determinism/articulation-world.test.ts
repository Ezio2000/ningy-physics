import { expect, it } from "vitest";
import {
  createWorld3D,
  Articulation,
  MassProperties3D,
  connectedArticulation,
  connectArticulation,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
it("restores a moving articulated tree under the live world gravity and substep clock", () => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2, gravity: [0, -7, 0] }),
    rig = new Articulation([
      {
        name: "root",
        parent: -1,
        joint: { kind: "free" },
        properties: MassProperties3D.sphere(0.4, 3),
      },
    ]);
  connectArticulation(w, "floating", rig);
  for (let i = 0; i < 20; i++) w.step();
  expect(rig.velocities[4]).toBeCloseTo(-7 / 6, 12);
  const other = openWorld(saveWorld(w));
  if (!(other instanceof PhysicsWorld3D)) throw new Error("Wrong dimension");
  for (let i = 0; i < 70; i++) {
    w.step();
    other.step();
  }
  expect(connectedArticulation(other, "floating").captureState()).toEqual(rig.captureState());
});
