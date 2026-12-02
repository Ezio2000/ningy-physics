import { expect, it } from "vitest";
import {
  createWorld3D,
  createWorld2D,
  PhysicsWorld2D,
  PhysicsWorld3D,
  box3D,
  halfSpace3D,
  circle,
  openWorld,
  saveWorld,
  stateHash,
  ReplayTimeline,
  AllPairs,
  type RigidWorld,
} from "@ningy/physics";
import type { StateValue } from "@ningy/physics-core";
it("restores cached manifold impulses, tensors, pending forces, joint identities and fractional clock bit for bit", () => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2 }, { broadPhase: new AllPairs() });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const a = w.createBody({
      shape: box3D([0.6, 0.4, 0.45]),
      position: [0, 1, 0],
      angularVelocity: [0.2, 1, 0.1],
    }),
    b = w.createBody({ position: [0, 2, 0] });
  const old = w.createBody({});
  w.destroyBody(old);
  const j = w.createDistanceJoint({ bodyA: a, bodyB: b, length: 1.2, compliance: 0.001 });
  for (let i = 0; i < 120; i++) w.step();
  w.advance(0.002);
  w.applyForce(a, [1, 0, 0.2], [0.1, 0.8, 0.1]);
  w.configure({ substeps: 3 });
  const before = stateHash(w.snapshot());
  w.getContacts();
  expect(stateHash(w.snapshot())).toBe(before);
  for (const format of ["json", "binary"] as const) {
    const restored = openWorld(format === "json" ? saveWorld(w, "json") : saveWorld(w));
    expect(restored).toBeInstanceOf(PhysicsWorld3D);
    const copy = restored as PhysicsWorld3D;
    expect(copy.hasBody(a)).toBe(false);
    expect(copy.jointForce(copy.jointAt(j.index)!)).toBe(w.jointForce(j));
    expect(stateHash(copy.snapshot())).toBe(before);
    const ref = PhysicsWorld3D.fromSnapshot(w.snapshot());
    const fresh = copy.createBody({}),
      expected = ref.createBody({});
    expect([fresh.index, fresh.generation]).toEqual([expected.index, expected.generation]);
    for (let i = 0; i < 240; i++) {
      const dt = i % 2 === 0 ? 0.006 : 0.011;
      copy.advance(dt);
      ref.advance(dt);
    }
    expect(copy.snapshot()).toEqual(ref.snapshot());
  }
});
it("replays command ticks and invalidates future checkpoints when replacing an input", () => {
  const w = createWorld2D({ gravity: [0, 0], timeStep: 0.1 });
  const ball = w.createBody({ shape: circle(0.5) });
  const timeline = new ReplayTimeline(w, 3);
  const apply = (world: RigidWorld, input: StateValue) => {
    if (!(world instanceof PhysicsWorld2D) || typeof input !== "number")
      throw new Error("Wrong input");
    world.applyImpulse(world.bodyAt(ball.index), [input, 0]);
  };
  timeline.append(1, 2);
  timeline.append(4, -1);
  const midway = timeline.replay(6, apply);
  timeline.checkpoint(midway);
  const original = timeline.replay(10, apply) as PhysicsWorld2D;
  expect(original.getBody(original.bodyAt(ball.index)).velocity[0]).toBe(1);
  timeline.truncate(4);
  timeline.append(4, 3);
  const corrected = timeline.replay(10, apply) as PhysicsWorld2D;
  expect(corrected.getBody(corrected.bodyAt(ball.index)).velocity[0]).toBe(5);
  for (let i = 0; i < 10; i++) {
    if (i === 1) apply(w, 2);
    if (i === 4) apply(w, 3);
    w.step();
  }
  expect(corrected.snapshot()).toEqual(w.snapshot());
});
it("restores named stage state and rejects a missing executable registry or a corrupt archive", () => {
  const w = createWorld2D({ gravity: [0, 0] });
  let value = 0;
  w.addExtension({
    name: "counter",
    stage: "after-step",
    step: () => {
      value++;
    },
    capture: () => value,
    restore: () => {},
  });
  w.step();
  const saved = w.snapshot();
  expect(() => PhysicsWorld2D.fromSnapshot(saved)).toThrow(/registry/);
  let recovered = 0;
  const other = PhysicsWorld2D.fromSnapshot(saved, {}, (world) => {
    world.addExtension({
      name: "counter",
      stage: "after-step",
      step: () => {
        recovered++;
      },
      capture: () => recovered,
      restore(s) {
        if (typeof s !== "number") throw new Error();
        recovered = s;
      },
    });
  });
  other.step();
  expect(recovered).toBe(2);
  expect(() => PhysicsWorld3D.fromSnapshot(saved)).toThrow();
});
