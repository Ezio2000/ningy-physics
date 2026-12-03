import { expect, it } from "vitest";
import { createWorld3D, box3D, halfSpace3D } from "@ningy/physics";
it("balances redundant face normals in one block iteration without a spurious angular kick", () => {
  const w = createWorld3D({
    timeStep: 0.1,
    gravity: [0, 0, 0],
    ccdMode: "sweep",
    solver: { blockSolving: true, velocityIterations: 1 },
  });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const box = w.createBody({
    shape: box3D([0.3, 0.4, 0.6]),
    position: [0, 5, 0],
    velocity: [0, -100, 0],
    collider: { restitution: 1 },
  });
  w.step();
  const s = w.getBody(box);
  expect(s.velocity[1]).toBeCloseTo(100, 7);
  expect(s.position[1]).toBeCloseTo(5.8, 8);
  expect(Math.hypot(...s.angularVelocity)).toBeLessThan(1e-9);
});
it("assigns zero normal impulse to lifting features in a partially supported impact", () => {
  const w = createWorld3D({
    timeStep: 0.0001,
    gravity: [0, 0, 0],
    solver: { velocityIterations: 1, positionIterations: 0, blockSolving: true },
  });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  w.createBody({
    shape: box3D([1, 0.2, 0.4]),
    position: [0, 0.19, 0],
    angularVelocity: [0, 0, 2],
    collider: { friction: 0 },
  });
  w.step();
  const points = w.getContacts().sort((a, b) => a.pointA[0] - b.pointA[0]);
  expect(points).toHaveLength(4);
  expect(points[0]!.normalImpulse + points[1]!.normalImpulse).toBeGreaterThan(0);
  expect(points[2]!.normalImpulse + points[3]!.normalImpulse).toBeCloseTo(0, 13);
});
it("solves the solid rows of a manifold whose other rows a hook turned into sensors", () => {
  function fall(blockSolving: boolean): number {
    const w = createWorld3D(
      { timeStep: 1 / 60, gravity: [0, 0, 0], solver: { blockSolving } },
      { collisionHooks: { modify: (c) => void (c.rax < 0 && c.raz < 0 && (c.sensor = true)) } },
    );
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    const box = w.createBody({
      shape: box3D([0.5, 0.5, 0.5]),
      position: [0, 0.49, 0],
      velocity: [0, -2, 0],
      collider: { friction: 0 },
    });
    w.step();
    expect(w.getContacts().filter((p) => p.normalImpulse > 0)).toHaveLength(3);
    return w.getBody(box).velocity[1];
  }
  expect(fall(true)).toBeGreaterThan(-1);
  expect(fall(true)).toBeCloseTo(fall(false), 6);
});
