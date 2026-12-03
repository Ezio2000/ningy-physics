import { stateRecord, stateArray } from "@ningy/physics-core";
import { expect, it } from "vitest";
import {
  createWorld3D,
  PhysicsWorld3D,
  ParticleSystem3D,
  ParticleEmitter,
  SoftMesh,
  Fluid3D,
  connectParticles,
  connectParticleGroups,
  connectedParticles,
  halfSpace3D,
  sphere,
  openWorld,
  ReplayTimeline,
  saveWorld,
  stateHash,
  encodeBinary,
} from "@ningy/physics";
it("restores a coupled emitter, PBF fluid, cloth topology and rigid contacts with identical future state", () => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2 });
  w.createBody({ shape: halfSpace3D([0, 1, 0]), type: "static" });
  w.createBody({ shape: sphere(0.07), position: [0, 0.3, 0] });
  const water = new ParticleSystem3D({ mass: 0.2, radius: 0.04 }),
    cloth = new ParticleSystem3D();
  new Fluid3D(water, { method: "pbf", smoothingRadius: 0.15 });
  new ParticleEmitter(water, { origin: [0, 0.45, 0], rate: 18, lifetime: 0.4, spread: 0.08 }, 111);
  const mesh = SoftMesh.cloth(cloth, {
    origin: [-0.1, 0.4, 0],
    columns: 3,
    rows: 3,
    spacing: 0.1,
    radius: 0.05,
  });
  cloth.destroy(mesh.vertices[4]!);
  connectParticles(w, water, { name: "water" });
  connectParticles(w, cloth, { name: "cloth" });
  connectParticleGroups(w, "water", "cloth", { name: "boundary" });
  for (let i = 0; i < 40; i++) w.step();
  const replay = new ReplayTimeline(w);
  const restored = openWorld(saveWorld(w, "json")) as PhysicsWorld3D;
  expect(stateHash(restored.snapshot())).toBe(stateHash(w.snapshot()));
  for (let i = 0; i < 120; i++) {
    w.step();
    restored.step();
  }
  expect(replay.replay(w.stepCount, () => {}).snapshot()).toEqual(w.snapshot());
  expect(connectedParticles(restored, "water").size).toBe(water.size);
  expect(restored.snapshot()).toEqual(w.snapshot());
});
it("removes a boundary registration with its material group and migrates original bare rigid-world archives", () => {
  const w = createWorld3D(),
    a = new ParticleSystem3D(),
    b = new ParticleSystem3D();
  const off = connectParticles(w, a, { name: "a" });
  const offB = connectParticles(w, b, { name: "b" });
  connectParticleGroups(w, "a", "b", { name: "ab" });
  off();
  expect(w.getExtension("ab")).toBeUndefined();
  offB();
  const current = w.snapshot(),
    contacts = stateRecord(current.contacts),
    columns = stateRecord(contacts.columns);
  const oldFields = stateArray(columns.fields).slice(0, -2),
    rows = columns.rows as number,
    bytes = (columns.bytes as Uint8Array).slice(0, oldFields.length * rows * 8);
  const v1 = {
    ...current,
    version: 1,
    extensions: [],
    contacts: { ...contacts, columns: { ...columns, fields: oldFields, bytes } },
  };
  expect(openWorld(encodeBinary(v1)).snapshot()).toEqual(current);
});
