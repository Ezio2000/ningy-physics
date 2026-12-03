import { expect, it } from "vitest";
import {
  createWorld3D,
  halfSpace3D,
  sphere,
  encodeBinary,
  openWorld,
  saveWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
import { stateRecord, stateArray } from "@ningy/physics-core";
it("migrates archived v3 contact columns with impulses and resumes an identical trajectory", () => {
  const world = createWorld3D();
  world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  world.createBody({ shape: sphere(0.5), position: [0, 0.5, 0] });
  for (let i = 0; i < 10; i++) world.step();
  const now = world.snapshot(),
    contacts = stateRecord(now.contacts),
    columns = stateRecord(contacts.columns),
    names = stateArray(columns.fields).slice(0, -2),
    length = names.length * (columns.rows as number) * 8;
  const old = {
    ...now,
    version: 3,
    contacts: {
      ...contacts,
      columns: { ...columns, fields: names, bytes: (columns.bytes as Uint8Array).slice(0, length) },
    },
  };
  const restored = openWorld(encodeBinary(old));
  if (!(restored instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(restored.getContacts()[0]?.normalImpulse).toBeGreaterThan(0);
  for (let i = 0; i < 20; i++) {
    restored.step();
    world.step();
  }
  expect(saveWorld(restored)).toEqual(saveWorld(world));
});
