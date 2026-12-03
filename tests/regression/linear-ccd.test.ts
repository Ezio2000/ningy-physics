import { expect, it } from "vitest";
import { createWorld2D, createWorld3D, circle, sphere, halfSpace2D } from "@ningy/physics";
it("resolves moving spheres at TOI and consumes the remainder with their new velocities", () => {
  const w = createWorld3D({ timeStep: 0.1, ccdMode: "sweep", gravity: [0, 0, 0] });
  const shape = sphere(0.5),
    collider = { restitution: 1 };
  const a = w.createBody({ shape, collider, position: [-5, 0, 0], velocity: [100, 0, 0] });
  const b = w.createBody({ shape, collider, position: [5, 0, 0], velocity: [-100, 0, 0] });
  w.step();
  expect(w.toiEvents).toBe(1);
  expect(w.ccdClampedTime).toBe(0);
  expect(w.getBody(a).position[0]).toBeCloseTo(-6, 12);
  expect(w.getBody(b).position[0]).toBeCloseTo(6, 12);
  expect(w.getBody(a).velocity[0]).toBe(-100);
  expect(w.getBody(b).velocity[0]).toBe(100);
});
it("stops safely at the next impact when a bounded sequence of bounces exceeds its budget", () => {
  const w = createWorld2D({ timeStep: 0.1, ccdMode: "sweep", gravity: [0, 0], maxToiEvents: 1 }),
    collider = { restitution: 1 };
  w.createBody({ type: "static", shape: halfSpace2D([1, 0]), collider });
  w.createBody({ type: "static", shape: halfSpace2D([-1, 0]), position: [2, 0], collider });
  const b = w.createBody({ position: [1, 0], velocity: [100, 0], shape: circle(0.25), collider });
  w.step();
  expect(w.toiEvents).toBe(1);
  expect(w.ccdClampedTime).toBeCloseTo(0.0775, 12);
  expect(w.getBody(b).position[0]).toBeCloseTo(0.25, 12);
});
it("does not reflect a fast near miss or a masked pair", () => {
  const w = createWorld3D({ timeStep: 0.1, ccdMode: "sweep", gravity: [0, 0, 0] });
  const shape = sphere(0.5);
  w.createBody({ type: "static", shape, position: [0, 0, 0] });
  w.createBody({ type: "static", shape, position: [1, 1.01, 0], collider: { mask: 0 } });
  const b = w.createBody({ shape, position: [-5, 1.01, 0], velocity: [100, 0, 0] });
  w.step();
  expect(w.toiEvents).toBe(0);
  expect(w.getBody(b).position[0]).toBeCloseTo(5);
});
