import { expect, it } from "vitest";
import { ContactBatch } from "@ningy/physics-constraints";
import { SparseIndex } from "@ningy/physics-core";
const contact = {
  nx: 1,
  ny: 0,
  nz: 0,
  depth: 0.01,
  friction: 0.5,
  restitution: 0,
  sensor: false,
  feature: 0,
  subshapeA: 0,
  subshapeB: 0,
  rax: 1,
  ray: 0,
  raz: 0,
  rbx: -1,
  rby: 0,
  rbz: 0,
};
it("retains stable impulses through dense compaction and evicts separated or recycled pairs", () => {
  const pose = { x: new Float64Array(4), y: new Float64Array(4) };
  const keys = new SparseIndex();
  for (let i = 0; i < 4; i++) keys.add(i);
  const c = new ContactBatch();
  c.begin();
  c.touch({ ...contact, a: 0, b: 1 }, keys, pose);
  c.touch({ ...contact, a: 1, b: 2 }, keys, pose);
  c.touch({ ...contact, a: 2, b: 3 }, keys, pose);
  c.end();
  c.data.fields.normalImpulse[2] = 7;
  c.forget(0);
  keys.remove(0);
  c.begin();
  c.touch({ ...contact, a: 2, b: 3 }, keys, pose);
  c.end();
  expect(c.size).toBe(1);
  expect(c.data.fields.b[0]).toBe(0);
  expect(c.data.fields.normalImpulse[0]).toBe(7);
  c.begin();
  c.touch({ ...contact, a: 2, b: 3, nx: -1 }, keys, pose);
  c.end();
  expect(c.data.fields.normalImpulse[0]).toBe(0);
  c.begin();
  c.end();
  expect(c.size).toBe(0);
});

it("persists independent features on one body pair after a manifold point disappears", () => {
  const keys = new SparseIndex();
  keys.add(0);
  keys.add(1);
  const pose = { x: Float64Array.of(0, 1), y: new Float64Array(2) },
    batch = new ContactBatch();
  batch.begin();
  for (const feature of [5, 9, 12]) batch.touch({ ...contact, feature, a: 0, b: 1 }, keys, pose);
  batch.end();
  batch.data.fields.normalImpulse[2] = 3;
  batch.begin();
  batch.touch({ ...contact, feature: 12, a: 0, b: 1 }, keys, pose);
  batch.end();
  expect(batch.size).toBe(1);
  expect(batch.data.fields.normalImpulse[0]).toBe(3);
  batch.forget(1);
  expect(batch.size).toBe(0);
});
