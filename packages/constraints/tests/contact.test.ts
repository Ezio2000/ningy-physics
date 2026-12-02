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
  armA: 1,
  armB: 1,
};
it("retains stable impulses through dense compaction and evicts separated or recycled pairs", () => {
  const keys = new SparseIndex();
  for (let i = 0; i < 4; i++) keys.add(i);
  const c = new ContactBatch();
  c.begin();
  c.touch({ ...contact, a: 0, b: 1 }, keys);
  c.touch({ ...contact, a: 1, b: 2 }, keys);
  c.touch({ ...contact, a: 2, b: 3 }, keys);
  c.end();
  c.data.fields.normalImpulse[2] = 7;
  c.forget(0);
  keys.remove(0);
  c.begin();
  c.touch({ ...contact, a: 2, b: 3 }, keys);
  c.end();
  expect(c.size).toBe(1);
  expect(c.data.fields.b[0]).toBe(0);
  expect(c.data.fields.normalImpulse[0]).toBe(7);
  c.begin();
  c.touch({ ...contact, a: 2, b: 3, nx: -1 }, keys);
  c.end();
  expect(c.data.fields.normalImpulse[0]).toBe(0);
  c.begin();
  c.end();
  expect(c.size).toBe(0);
});
