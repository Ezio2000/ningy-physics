import { expect, it } from "vitest";
import {
  CapsuleCharacter,
  createWorld3D,
  openWorld,
  saveWorld,
  halfSpace3D,
  PhysicsWorld3D,
} from "@ningy/physics";
it("rebinds a moving character and its supporting body across a binary archive", () => {
  const w = createWorld3D({ timeStep: 1 / 120 });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const c = CapsuleCharacter.create(w, "walker", { position: [0, 0.9, 0] });
  c.setDesiredVelocity([1, 0, 0]);
  for (let i = 0; i < 20; i++) w.step();
  c.jump(4.5);
  const archive = saveWorld(w),
    restored = openWorld(archive);
  if (!(restored instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(saveWorld(restored)).toEqual(archive);
  for (let i = 0; i < 90; i++) {
    w.step();
    restored.step();
  }
  expect(saveWorld(restored)).toEqual(saveWorld(w));
});
