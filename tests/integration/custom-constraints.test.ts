import { expect, it } from "vitest";
import {
  ConstraintRegistry,
  createWorld2D,
  createWorld3D,
  PhysicsWorld2D,
  openWorld,
  saveWorld,
} from "@ningy/physics";
const zero = [0, 0, 0] as const;
function types(version = 1) {
  const registry = new ConstraintRegistry();
  registry.register(
    "rack-drive",
    version,
    (raw) => {
      if (typeof raw !== "number" || !Number.isFinite(raw))
        throw new RangeError("Invalid rack ratio");
      return raw;
    },
    (ratio, ctx, emit) => {
      expect(ctx.dimension).toBe(2);
      emit({
        channel: 0,
        linearA: zero,
        angularA: [0, 0, ratio],
        linearB: [-1, 0, 0],
        angularB: zero,
      });
    },
  );
  return registry;
}
it("couples angular and linear momentum through a registered nonholonomic row and its island", () => {
  const registry = types(),
    w = createWorld2D({ gravity: [0, 0], timeStep: 0.01 }, { constraintRegistry: registry }),
    a = w.createBody({ mass: 1, inertia: 2, angularVelocity: 3 }),
    b = w.createBody({ mass: 2 });
  const id = w.createConstraint({ type: "rack-drive", bodyA: a, bodyB: b, parameters: 0.5 });
  w.step();
  expect(w.getBody(a).angularVelocity).toBeCloseTo(2.4, 10);
  expect(w.getBody(b).velocity[0]).toBeCloseTo(1.2, 10);
  expect(w.jointFeedback(id).force[0]).toBeCloseTo(240, 8);
  expect(w.islandCount).toBe(1);
  expect(() => w.configureConstraint(id, "bad")).toThrow();
  w.configureConstraint(id, 1);
  w.step();
  expect(w.getBody(b).velocity[0]).toBeCloseTo(w.getBody(a).angularVelocity);
  const saved = saveWorld(w);
  expect(() => openWorld(saved)).toThrow(/constraint type/);
  expect(() => openWorld(saved, { algorithms2D: { constraintRegistry: types(2) } })).toThrow(
    /incompatible/,
  );
  const replica = openWorld(saved, { algorithms2D: { constraintRegistry: types() } });
  if (!(replica instanceof PhysicsWorld2D)) throw Error("dimension");
  expect(replica.inspectJoints()[0]!.kind).toBe("rack-drive");
  for (let i = 0; i < 20; i++) {
    w.step();
    replica.step();
  }
  expect(saveWorld(w)).toEqual(saveWorld(replica));
  w.destroyBody(a);
  expect(w.hasJoint(id)).toBe(false);
  expect(w.jointCount).toBe(0);
});
it("solves custom and native frame rows in the same pass and retains per-type break feedback", () => {
  const w = createWorld3D({ gravity: [0, -10, 0], timeStep: 0.01 });
  w.constraintTypes.register(
    "height",
    1,
    (s) => {
      if (typeof s !== "number") throw Error();
      return s;
    },
    (height, c, emit) =>
      emit({
        channel: 0,
        linearA: [0, -1, 0],
        linearB: [0, 1, 0],
        angularA: zero,
        angularB: zero,
        error: c.poseB.position[1] - c.poseA.position[1] - height,
      }),
  );
  const a = w.createBody({ type: "static" }),
    b = w.createBody({ position: [0, 1, 0] }),
    c = w.createBody({ position: [0, 2, 0] });
  w.createJoint({ kind: "fixed", bodyA: b, bodyB: c, anchorB: [0, -1, 0] });
  w.createConstraint({ type: "height", bodyA: a, bodyB: b, parameters: 1 });
  for (let i = 0; i < 120; i++) w.step();
  expect(w.getBody(b).position[1]).toBeCloseTo(1, 2);
  expect(w.getBody(c).position[1]).toBeCloseTo(2, 2);
  const d = w.createBody({ position: [5, 1, 0] }),
    breaking = w.createConstraint({
      type: "height",
      parameters: 1,
      bodyA: a,
      bodyB: d,
      breakForce: 0.5,
    });
  const events = w.events;
  w.step();
  expect(w.hasJoint(breaking)).toBe(false);
  expect(
    events.drain().some((e) => e.kind === "joint-break" && e.joint.index === breaking.index),
  ).toBe(true);
});
