import { expect, it } from "vitest";
import { createWorld2D, createWorld3D, saveWorld, openWorld, PhysicsWorld3D } from "@ningy/physics";
import { axisAngle, rotateVector } from "@ningy/physics-math";
it("holds fixed local anchors, closes slider and hinge constraints, and keeps their free coordinates", () => {
  for (const [kind, axes, spin] of [
    ["fixed", [0, 0, 0], 0],
    ["prismatic", [1, 0, 0], 0],
    ["revolute", [0, 0, 0], 1.2],
    ["cylindrical", [1, 0, 0], 1.2],
    ["ball-socket", [0, 0, 0], 1.2],
    ["planar", [1, 2, 0], 0],
  ] as const) {
    const w = createWorld3D({ timeStep: 1 / 120, gravity: [0, 0, 0], sleepingEnabled: false }),
      a = w.createBody({ type: "static" }),
      b = w.createBody({ velocity: [1, 2, 3], angularVelocity: [1.2, 0.3, 0.4] });
    const joint = w.createJoint({ kind, bodyA: a, bodyB: b });
    for (let i = 0; i < 120; i++) w.step();
    expect(w.getBody(b).position).toEqual(axes.map((x) => expect.closeTo(x, 6)));
    expect(w.getBody(b).angularVelocity[0]).toBeCloseTo(spin, 5);
    expect(w.jointFeedback(joint).error).toBeLessThan(1e-5);
  }
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 1 / 120 }),
    a = w.createBody({ type: "kinematic", angularVelocity: [0, 0, 1] }),
    b = w.createBody({ position: [2, 0, 0] });
  w.createJoint({ kind: "fixed", bodyA: a, bodyB: b });
  for (let i = 0; i < 100; i++) w.step();
  expect(w.getBody(b).position).toEqual(
    rotateVector(w.getBody(a).orientation, [2, 0, 0]).map((v) => expect.closeTo(v, 3)),
  );
});
it("limits motor effort and unwrapped shaft angle, and breaks a constrained actuator by torque", () => {
  const w = createWorld2D({ timeStep: 0.01, gravity: [0, 0] }),
    a = w.createBody({ type: "static" }),
    b = w.createBody({ inertia: 1 });
  const id = w.createJoint({
    kind: "revolute",
    bodyA: a,
    bodyB: b,
    axes: { rz: { mode: "limited", lower: -1, upper: 7, drive: { velocity: 4, maximum: 2 } } },
  });
  w.step();
  expect(w.getBody(b).angularVelocity).toBeCloseTo(0.02, 13);
  expect(w.jointFeedback(id).torque[2]).toBeCloseTo(2, 12);
  for (let i = 0; i < 400; i++) w.step();
  expect(w.getBody(b).angle).toBeCloseTo(7, 3);
  expect(w.jointFeedback(id).coordinates[5]).toBeCloseTo(7, 3);
  w.destroyJoint(id);
  const broken = w.createJoint({ kind: "fixed", bodyA: a, bodyB: b, breakTorque: 1 });
  w.applyAngularImpulse(b, 2);
  w.step();
  expect(w.hasJoint(broken)).toBe(false);
});
it("obtains analytic Atwood tension and ratio-coupled gear speeds, and leaves a slack rope unloaded", () => {
  const w = createWorld2D({ timeStep: 1 / 240, gravity: [0, -9] }),
    a = w.createBody({ position: [0, 0], mass: 1 }),
    b = w.createBody({ position: [2, 0], mass: 2 });
  const j = w.createJoint({ kind: "pulley", bodyA: a, bodyB: b, groundA: [0, 2], groundB: [2, 2] });
  for (let i = 0; i < 60; i++) w.step();
  expect(w.jointForce(j)).toBeCloseTo(12, 8);
  expect(w.getBody(a).velocity[1]).toBeCloseTo(0.75, 1);
  expect(w.getBody(b).velocity[1]).toBeCloseTo(-0.75, 1);
  const g = createWorld2D({ gravity: [0, 0], timeStep: 0.005 }),
    x = g.createBody({ inertia: 1, angularVelocity: 3 }),
    y = g.createBody({ inertia: 2 });
  const gear = g.createJoint({ kind: "gear", bodyA: x, bodyB: y, ratio: 2 });
  for (let i = 0; i < 180; i++) g.step();
  expect(g.getBody(x).angularVelocity + 2 * g.getBody(y).angularVelocity).toBeCloseTo(0, 5);
  expect(g.jointFeedback(gear).error).toBeLessThan(1e-6);
  const rope = g.createJoint({ kind: "rope", bodyA: x, bodyB: y, length: 5 });
  g.step();
  expect(g.jointForce(rope)).toBe(0);
});
it("enforces universal orthogonality, cone swing and independent D6 servo and spring response", () => {
  for (const kind of ["universal", "cone-twist"] as const) {
    const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.005 }),
      a = w.createBody({ type: "static" }),
      b = w.createBody({ angularVelocity: [1, 4, 3] });
    w.createJoint({ kind, bodyA: a, bodyB: b, swingLimit: 0.3 });
    for (let i = 0; i < 500; i++) w.step();
    const q = w.getBody(b).orientation;
    if (kind === "universal") expect(Math.abs(rotateVector(q, [0, 1, 0])[0])).toBeLessThan(1e-4);
    else expect(Math.acos(rotateVector(q, [1, 0, 0])[0])).toBeLessThan(0.301);
  }
  for (const kind of ["d6", "spring"] as const) {
    const w = createWorld3D({ timeStep: 0.005, gravity: [0, 0, 0] }),
      a = w.createBody({ type: "static" }),
      b = w.createBody({ position: [2, 0, 0] });
    w.createJoint(
      kind === "spring"
        ? { kind, bodyA: a, bodyB: b, length: 1, stiffness: 25, damping: 7 }
        : {
            kind,
            bodyA: a,
            bodyB: b,
            anchorB: [0, 0, 0],
            axes: { x: { drive: { position: 1, stiffness: 25, damping: 7, maximum: 100 } } },
          },
    );
    for (let i = 0; i < 900; i++) w.step();
    expect(w.getBody(b).position[0]).toBeCloseTo(1, 2);
  }
});
it("archives mixed joint types, recycles identities and continues frames and motor impulses exactly", () => {
  const w = createWorld3D({ timeStep: 0.01 }),
    a = w.createBody({ type: "static" }),
    b = w.createBody({ position: [1, 0, 0], orientation: axisAngle([0, 1, 1], 0.24) }),
    c = w.createBody({ position: [2, 0, 0] });
  const del = w.createDistanceJoint({ bodyA: b, bodyB: c }),
    hinge = w.createJoint({
      kind: "revolute",
      axis: [0, 0, 1],
      bodyA: a,
      bodyB: b,
      axes: { rx: { drive: { velocity: 0.5, maximum: 4 } } },
    });
  w.destroyJoint(del);
  const rope = w.createJoint({ kind: "rope", bodyA: b, bodyB: c, length: 1 });
  expect(rope.index).toBe(del.index);
  expect(w.hasJoint(del)).toBe(false);
  expect(w.jointAt(hinge.index)).toBe(hinge);
  for (let i = 0; i < 50; i++) w.step();
  const other = openWorld(saveWorld(w));
  if (!(other instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(other.jointCount).toBe(2);
  for (let i = 0; i < 50; i++) {
    w.step();
    other.step();
  }
  expect(saveWorld(other)).toEqual(saveWorld(w));
  w.destroyBody(b);
  expect(w.jointCount).toBe(0);
});
