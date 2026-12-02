import { expect, it } from "vitest";
import { ContactBatch, DistanceConstraints } from "@ningy/physics-constraints";
import { HandleTable, SparseIndex } from "@ningy/physics-core";
import { BufferBudget } from "@ningy/physics-memory";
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
it("accepts only unsigned sparse endpoint keys before allocating a distance joint", () => {
  const joints = new DistanceConstraints();
  for (const bad of [-1, 0.5, 0xffffffff]) {
    expect(() => joints.create(bad, 0, 1)).toThrow(/endpoint/);
    expect(() => joints.create(0, bad, 1)).toThrow(/endpoint/);
  }
  const joint = joints.create(4, 0xfffffffe, 1);
  expect(joint.index).toBe(0);
  expect(joints.endpoints(joint)).toEqual([4, 0xfffffffe]);
});
it("preserves the pair cache when a new contact exceeds its buffer budget", () => {
  const budget = new BufferBudget(new ContactBatch(1).data.byteLength);
  const batch = new ContactBatch({ capacity: 1, budget });
  const bodies = new SparseIndex(),
    pose = { x: new Float64Array(3), y: new Float64Array(3) };
  for (const key of [0, 1, 2]) bodies.add(key);
  batch.begin();
  batch.touch({ ...contact, a: 0, b: 1 }, bodies, pose);
  const saved = batch.captureState();
  expect(() => batch.touch({ ...contact, a: 1, b: 2 }, bodies, pose)).toThrow(/budget/);
  expect(batch.captureState()).toEqual(saved);
  batch.forget(0);
  batch.touch({ ...contact, a: 1, b: 2 }, bodies, pose);
  expect(batch.size).toBe(1);
});
it("leaves shared joint handles and contact membership intact when an archive rejects an endpoint", () => {
  const source = new DistanceConstraints();
  source.create(0, 1, 2);
  const shared = new HandleTable<"distance-constraint">(),
    existing = shared.allocate();
  const target = new DistanceConstraints(shared),
    before = target.captureState();
  const rejectSecond = (key: number) => {
    if (key === 1) throw new RangeError("missing endpoint");
  };
  expect(() => target.loadRows(source.captureState(), rejectSecond)).toThrow(/missing endpoint/);
  expect(target.captureState()).toEqual(before);
  expect(shared.has(existing)).toBe(true);
  target.loadRows(source.captureState(), () => {});
  expect(target.endpoints(target.at(0)!)).toEqual([0, 1]);
  const inputs = new SparseIndex(),
    savedContacts = new ContactBatch(),
    restored = new ContactBatch();
  inputs.add(0);
  inputs.add(1);
  savedContacts.begin();
  savedContacts.touch({ ...contact, a: 0, b: 1 }, inputs, {
    x: Float64Array.of(0, 1),
    y: new Float64Array(2),
  });
  savedContacts.end();
  const empty = restored.captureState();
  expect(() => restored.loadState(savedContacts.captureState(), rejectSecond)).toThrow(
    /missing endpoint/,
  );
  expect(restored.captureState()).toEqual(empty);
  restored.loadState(savedContacts.captureState(), () => {});
  expect(restored.captureState()).toEqual(savedContacts.captureState());
});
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
