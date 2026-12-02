import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  convexHull2D,
  convexHull3D,
  halfSpace2D,
  halfSpace3D,
  capsule2D,
  capsule3D,
  cylinder,
  cone,
  box3D,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
  sphere,
} from "@ningy/physics";
it("rests solid surfaces at their center-of-mass height in both dimensional worlds", () => {
  for (const [shape, height, contacts] of [
    [capsule3D(0.4, 0.6), 1, 1],
    [cylinder(0.5, 0.9), 0.9, 4],
    [cone(0.7, 1), 0.5, 4],
  ] as const) {
    const w = createWorld3D({ timeStep: 1 / 120, substeps: 2, solver: { blockSolving: true } });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    const id = w.createBody({ shape, position: [0, 3, 0] });
    for (let i = 0; i < 360; i++) w.step();
    expect(w.getBody(id).position[1]).toBeCloseTo(height, 2);
    expect(w.getContacts()).toHaveLength(contacts);
    expect(w.raycast([0, 4, 0], [0, -1, 0])?.body).toEqual(id);
  }
  const w = createWorld2D({ timeStep: 1 / 120, substeps: 2 });
  w.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
  const cap = w.createBody({ shape: capsule2D(0.2, 0.4), position: [0, 2] }),
    poly = w.createBody({
      shape: convexHull2D([
        [0, 0],
        [2, 0],
        [0, 2],
      ]),
      position: [4, 2],
    });
  for (let i = 0; i < 360; i++) w.step();
  expect(w.getBody(cap).position[1]).toBeCloseTo(0.6, 2);
  expect(w.getBody(poly).position[1]).toBeCloseTo(2 / 3, 2);
});
it("uses a complete two-point impact patch for a fast sideways capsule", () => {
  const w = createWorld3D({
    timeStep: 0.1,
    gravity: [0, 0, 0],
    ccdMode: "sweep",
    solver: { blockSolving: true },
  });
  const id = w.createBody({
    shape: capsule3D(0.2, 0.4),
    position: [-10, 0, 0],
    velocity: [300, 0, 0],
    collider: { restitution: 1 },
  });
  w.createBody({ type: "static", shape: box3D([0.01, 2, 2]), collider: { restitution: 1 } });
  w.step();
  const state = w.getBody(id);
  expect(state.position[0]).toBeCloseTo(-20.42, 6);
  expect(state.velocity[0]).toBeCloseTo(-300, 6);
  expect(Math.hypot(...state.angularVelocity)).toBeLessThan(1e-8);
  expect(w.ccdClampedTime).toBe(0);
});
it("restores the exact hull feature indices and witnesses while preserving independent world state", () => {
  const w = createWorld3D({ timeStep: 1 / 120 }),
    h = convexHull3D([
      [0, 0, 0],
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ]);
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  w.createBody({ shape: h, position: [0, 1.3, 0], angularVelocity: [0, 1, 0.3] });
  w.createBody({ shape: sphere(0.4), position: [0.4, 2, 0] });
  for (let i = 0; i < 50; i++) w.step();
  const second = openWorld(saveWorld(w));
  if (!(second instanceof PhysicsWorld3D)) throw new Error("dimension");
  for (let i = 0; i < 100; i++) {
    w.step();
    second.step();
  }
  expect(saveWorld(second)).toEqual(saveWorld(w));
});
